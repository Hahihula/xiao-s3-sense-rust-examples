//! Demo 13: time-lapse and motion camera with a web gallery.
//!
//! The camera streams 640 x 480 JPEG frames. For each frame the demo decodes
//! only the luma DC coefficients (a brightness map of 80 x 60 blocks) and
//! compares it with a learned background (`motion::MotionDetector`). Frames
//! are saved to `CAM/` on the microSD card:
//!
//! - `T0000001.JPG`, ...: a time-lapse frame every 30 s (adjustable, 0 = off)
//! - `M0000001.JPG`, ...: when motion is detected, at most one every 2 s
//! - `P0000001.JPG`, ...: when BOOT or "Take photo" on the page is pressed
//!
//! Numbering continues after a restart. With `WIFI_SSID` / `WIFI_PASSWORD`
//! set at build time, a web page on port 80 shows a live view, the motion
//! level, the settings and a gallery of the photos on the card (open,
//! delete), and the files get the real date from NTP. Without Wi-Fi (or
//! without a card) the rest still works; the console logs statistics every
//! 5 s.
//!
//! ```text
//! WIFI_SSID='my network' WIFI_PASSWORD='secret' cargo run --release --bin 13_timelapse_motion
//! ```
//!
//! HTTP API: `GET /` (page), `/latest.jpg`, `/photo/<name>`,
//! `/api/status`, `/api/photos?kind=motion&limit=60`, `/api/shoot`,
//! `/api/delete?name=M0000001.JPG`,
//! `/api/config?timelapse=30&motion=1&permille=15&threshold=14&gap=2`.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

extern crate alloc;

use alloc::{string::String, vec::Vec};
use core::{
    alloc::Layout,
    cell::Cell,
    fmt::Write as _,
    sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering},
};

use embassy_executor::Spawner;
use embassy_net::{
    Stack,
    tcp::{Error as TcpError, TcpSocket},
};
use embassy_sync::{
    blocking_mutex::{Mutex as BlockingMutex, raw::CriticalSectionRawMutex},
    mutex::Mutex,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embedded_io_async::Write;
use esp_alloc::MemoryCapability;
use esp_backtrace as _;
use log::{info, warn};
use static_cell::ConstStaticCell;
use xiao_esp32s3_sense::{
    board,
    button::BootButton,
    camera::{Camera, FrameSize, MAX_FRAME_BYTES},
    camera_pins,
    jpeg_dc::LumaMapper,
    motion::{Config as MotionConfig, MotionDetector},
    sdcard::{
        SdCard,
        embedded_sdmmc::{TimeSource, Timestamp},
    },
};
use xiao_esp32s3_sense_app::{
    http,
    net::{self, Clock, NTP_SERVER},
    photo_store::PhotoStore,
    photos::{Kind, PhotoName},
};
use xiao_esp32s3_sense_examples::demo::halt;

esp_bootloader_esp_idf::esp_app_desc!();

const PAGE: &str = include_str!("../../assets/timelapse_motion.html");
const FRAME_SIZE: FrameSize = FrameSize::Vga;
const QUALITY: u8 = 12;
/// Statistics interval.
const STATS_EVERY: Duration = Duration::from_secs(5);
/// Brightness map size for frames up to UXGA (200 x 150 blocks).
const MAP_BYTES: usize = 200 * 150;
/// Web server tasks: the page, the live view and gallery images in parallel.
const SERVERS: usize = 3;
/// A client whose data isn't acknowledged for this long is dropped.
const CLIENT_TIMEOUT: Duration = Duration::from_secs(10);
/// Photos listed per request at most.
const MAX_LIST: usize = 200;

// Settings, changed from the page.
/// Seconds between time-lapse frames, 0 = off.
static TIMELAPSE_S: AtomicU32 = AtomicU32::new(30);
static MOTION_ON: AtomicBool = AtomicBool::new(true);
/// Seconds between motion photos at least.
static MOTION_GAP_S: AtomicU32 = AtomicU32::new(2);
static THRESHOLD: AtomicU8 = AtomicU8::new(14);
static PERMILLE: AtomicU16 = AtomicU16::new(15);

// State for the page.
static FPS_X10: AtomicU32 = AtomicU32::new(0);
static MOTION_NOW: AtomicU16 = AtomicU16::new(0);
static SAVED: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];
static LAST_PHOTO: BlockingMutex<CriticalSectionRawMutex, Cell<Option<PhotoName>>> =
    BlockingMutex::new(Cell::new(None));
/// Wall clock, once NTP has answered.
static CLOCK: BlockingMutex<CriticalSectionRawMutex, Cell<Option<Clock>>> =
    BlockingMutex::new(Cell::new(None));

/// A photo was requested (BOOT button or page).
static PHOTO_REQUEST: AtomicBool = AtomicBool::new(false);
/// The page wants a fresh frame in [`LATEST`].
static LATEST_WANTED: AtomicBool = AtomicBool::new(false);

/// The photo store, shared by the camera loop and the web server.
static STORE: Mutex<CriticalSectionRawMutex, Option<PhotoStore<'static, NetTime>>> =
    Mutex::new(None);

/// The latest frame for the live view, in PSRAM.
struct Latest {
    data: &'static mut [u8],
    len: usize,
    seq: u32,
}

static LATEST: Mutex<CriticalSectionRawMutex, Option<Latest>> = Mutex::new(None);

/// File dates from NTP; a fixed date until it has answered.
struct NetTime;

impl TimeSource for NetTime {
    fn get_timestamp(&self) -> Timestamp {
        match CLOCK.lock(Cell::get) {
            Some(clock) => {
                let t = clock.now();
                Timestamp {
                    year_since_1970: (t.year - 1970).clamp(0, 255) as u8,
                    zero_indexed_month: t.month - 1,
                    zero_indexed_day: t.day - 1,
                    hours: t.hour,
                    minutes: t.minute,
                    seconds: t.second,
                }
            }
            None => Timestamp {
                year_since_1970: 56,
                zero_indexed_month: 0,
                zero_indexed_day: 0,
                hours: 0,
                minutes: 0,
                seconds: 0,
            },
        }
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // The Wi-Fi driver needs about 60 KiB more internal RAM.
    xiao_esp32s3_sense_examples::start!(
        p,
        "Demo 13: time-lapse and motion camera",
        extra_heap = 96 * 1024
    );
    let psram = board::psram_heap(p.PSRAM);
    info!("PSRAM heap: {} KiB", psram / 1024);

    let card = match SdCard::new(p.SPI2, p.GPIO7, p.GPIO8, p.GPIO9, p.GPIO21) {
        Ok(card) => card,
        Err(e) => halt("SD setup failed", e).await,
    };
    // Without a card the demo still detects motion, it just saves nothing.
    match PhotoStore::open(card, NetTime) {
        Ok(store) => {
            info!(
                "SD: {} photos in CAM/ (last T{} M{} P{})",
                store.photos(),
                store.last(Kind::Timelapse),
                store.last(Kind::Motion),
                store.last(Kind::Photo)
            );
            *STORE.lock().await = Some(store);
        }
        Err(e) => warn!("SD card not usable ({e:?}): photos are not saved"),
    }

    let sccb = match board::i2c_camera(p.I2C1, p.GPIO40, p.GPIO39) {
        Ok(i2c) => i2c,
        Err(e) => halt("camera I2C init failed", e).await,
    };
    let mut camera = match Camera::new(
        p.LCD_CAM,
        p.DMA_CH0,
        camera_pins!(p),
        sccb,
        FRAME_SIZE,
        QUALITY,
    )
    .await
    {
        Ok(camera) => camera,
        Err(e) => halt("camera init failed", e).await,
    };
    let (w, h) = FRAME_SIZE.size();
    info!("Camera: {w} x {h}, quality {QUALITY}. BOOT takes a photo");
    *LATEST.lock().await = Some(Latest {
        data: psram_buffer(MAX_FRAME_BYTES),
        len: 0,
        seq: 0,
    });
    spawner.spawn(button_task(BootButton::new(p.GPIO0)).expect("spawn button task"));
    if let Some(stack) = net::start_wifi_from_env(&spawner, p.WIFI) {
        spawner.spawn(net_task(spawner, stack).expect("spawn net task"));
    }

    camera_loop(&mut camera).await
}

/// Captures frames, detects motion and saves photos, forever.
#[allow(
    clippy::large_stack_frames,
    reason = "called once from main; the capture future is part of main's"
)]
async fn camera_loop(camera: &mut Camera<'_>) -> ! {
    // The decoder tables (11 KiB) live in a static, not on the stack.
    static MAPPER: ConstStaticCell<LumaMapper> = ConstStaticCell::new(LumaMapper::new());
    let mapper = MAPPER.take();
    let mut map = alloc::vec![0u8; MAP_BYTES];
    let mut detector = MotionDetector::new(MotionConfig::default());

    let mut timelapse_s = TIMELAPSE_S.load(Ordering::Relaxed);
    // The first time-lapse frame after the motion warm-up.
    let mut next_timelapse = Instant::now() + Duration::from_secs(6);
    let mut last_motion_photo: Option<Instant> = None;

    let mut stats_since = Instant::now();
    let mut frames = 0u32;
    let mut decode_us = 0u64;
    let mut max_permille = 0u16;
    let mut bad = 0u32;
    let mut latest_seq = 0u32;
    loop {
        let frame = match camera.capture_frame().await {
            Ok(frame) => frame,
            Err(e) => {
                warn!("capture failed: {e:?}");
                continue;
            }
        };
        let (frame, restarted) = (frame.jpeg, frame.after_restart);
        frames += 1;

        // Settings from the page.
        let config = MotionConfig {
            threshold: THRESHOLD.load(Ordering::Relaxed),
            min_changed_permille: PERMILLE.load(Ordering::Relaxed),
            ..detector.config()
        };
        if config != detector.config() {
            detector.set_config(config);
        }
        let interval = TIMELAPSE_S.load(Ordering::Relaxed);
        if interval != timelapse_s {
            timelapse_s = interval;
            next_timelapse = Instant::now() + Duration::from_secs(u64::from(interval));
        }

        let t0 = Instant::now();
        let motion = match mapper.luma_map(frame, &mut map) {
            Ok(size) => detector.update(&map, size),
            Err(e) => {
                bad += 1;
                warn!(
                    "frame not decodable: {e:?} ({} bytes{})",
                    frame.len(),
                    if restarted {
                        ", first after a stream restart"
                    } else {
                        ""
                    }
                );
                continue;
            }
        };
        decode_us += t0.elapsed().as_micros();
        max_permille = max_permille.max(motion.permille);
        MOTION_NOW.store(motion.permille, Ordering::Relaxed);

        if LATEST_WANTED.swap(false, Ordering::Relaxed)
            && let Some(latest) = LATEST.lock().await.as_mut()
        {
            latest.data[..frame.len()].copy_from_slice(frame);
            latest.len = frame.len();
            latest_seq = latest_seq.wrapping_add(1);
            latest.seq = latest_seq;
        }

        let now = Instant::now();
        let gap = Duration::from_secs(u64::from(MOTION_GAP_S.load(Ordering::Relaxed)));
        let kind = if PHOTO_REQUEST.swap(false, Ordering::Relaxed) {
            Some(Kind::Photo)
        } else if motion.detected
            && MOTION_ON.load(Ordering::Relaxed)
            && last_motion_photo.is_none_or(|t| now - t >= gap)
        {
            last_motion_photo = Some(now);
            Some(Kind::Motion)
        } else if timelapse_s > 0 && now >= next_timelapse {
            next_timelapse = now + Duration::from_secs(u64::from(timelapse_s));
            Some(Kind::Timelapse)
        } else {
            None
        };
        if let Some(kind) = kind {
            save(kind, frame, motion.permille).await;
        }

        let elapsed = stats_since.elapsed();
        if elapsed >= STATS_EVERY {
            let ms = elapsed.as_millis().max(1);
            let fps_x10 = (u64::from(frames) * 10_000 / ms) as u32;
            FPS_X10.store(fps_x10, Ordering::Relaxed);
            info!(
                "{}.{} frames/s | map {} ms/frame | motion up to {} \u{2030} | {} bad frames | saved T{} M{} P{} | stream restarts {}",
                fps_x10 / 10,
                fps_x10 % 10,
                decode_us / u64::from(frames.max(1)) / 1000,
                max_permille,
                bad,
                SAVED[0].load(Ordering::Relaxed),
                SAVED[1].load(Ordering::Relaxed),
                SAVED[2].load(Ordering::Relaxed),
                camera.restarts()
            );
            stats_since = Instant::now();
            frames = 0;
            decode_us = 0;
            max_permille = 0;
            bad = 0;
        }
    }
}

/// Saves `jpeg` as a photo of `kind`, if there is a card.
#[allow(
    clippy::large_stack_frames,
    reason = "awaited in the camera loop; the store lock future is part of main's"
)]
async fn save(kind: Kind, jpeg: &[u8], permille: u16) {
    let mut store = STORE.lock().await;
    let Some(store) = store.as_mut() else {
        return;
    };
    let t0 = Instant::now();
    match store.save(kind, jpeg) {
        Ok(name) => {
            SAVED[kind.index()].fetch_add(1, Ordering::Relaxed);
            LAST_PHOTO.lock(|p| p.set(Some(name)));
            if kind == Kind::Motion {
                info!(
                    "motion saved: {name}, {} KiB in {} ms ({permille} \u{2030} of the picture changed)",
                    jpeg.len() / 1024,
                    t0.elapsed().as_millis()
                );
            } else {
                info!(
                    "{} saved: {name}, {} KiB in {} ms",
                    kind.name(),
                    jpeg.len() / 1024,
                    t0.elapsed().as_millis()
                );
            }
        }
        Err(e) => warn!("saving a {} photo failed: {e:?}", kind.name()),
    }
}

/// A never-freed, zeroed buffer of `len` bytes in PSRAM.
fn psram_buffer(len: usize) -> &'static mut [u8] {
    let layout = Layout::from_size_align(len, 4).expect("valid layout");
    // SAFETY: the layout has a non-zero size.
    let ptr = unsafe { esp_alloc::HEAP.alloc_caps(MemoryCapability::External.into(), layout) };
    assert!(!ptr.is_null(), "out of PSRAM");
    // SAFETY: a fresh allocation of `len` bytes, zeroed before use and never
    // freed, so it can be borrowed for 'static.
    unsafe {
        ptr.write_bytes(0, len);
        core::slice::from_raw_parts_mut(ptr, len)
    }
}

#[embassy_executor::task]
async fn button_task(mut button: BootButton<'static>) {
    loop {
        button.wait_for_press().await;
        PHOTO_REQUEST.store(true, Ordering::Relaxed);
        button.wait_for_release().await;
    }
}

/// Waits for DHCP, starts the web server, then keeps the clock synced.
#[allow(
    clippy::large_stack_frames,
    reason = "the NTP socket buffers live in the task's static future"
)]
#[embassy_executor::task]
async fn net_task(spawner: Spawner, stack: Stack<'static>) {
    stack.wait_config_up().await;
    net::print_config(stack);
    for _ in 0..SERVERS {
        spawner.spawn(web_task(stack, psram_buffer(MAX_FRAME_BYTES)).expect("spawn web task"));
    }
    if let Some(config) = stack.config_v4() {
        info!("Open http://{}/ in a browser", config.address.address());
    }
    loop {
        match Clock::sync(stack, NTP_SERVER).await {
            Ok(clock) => {
                if CLOCK.lock(Cell::get).is_none() {
                    info!("NTP: {}, photos get this date", clock.now());
                }
                CLOCK.lock(|c| c.set(Some(clock)));
                Timer::after(Duration::from_secs(3600)).await;
            }
            Err(e) => {
                warn!("NTP query to {NTP_SERVER} failed: {e}");
                Timer::after(Duration::from_secs(30)).await;
            }
        }
    }
}

/// Accepts connections on port 80 and answers them, one at a time.
#[allow(
    clippy::large_stack_frames,
    reason = "the socket buffers live in the task's future, which embassy keeps in a static pool"
)]
#[embassy_executor::task(pool_size = SERVERS)]
async fn web_task(stack: Stack<'static>, buf: &'static mut [u8]) -> ! {
    let mut rx = [0u8; 1024];
    let mut tx = [0u8; 8192];
    loop {
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
        socket.set_timeout(Some(CLIENT_TIMEOUT));
        if let Err(e) = socket.accept(80).await {
            warn!("accept failed: {e:?}");
            continue;
        }
        // The only TCP error is a reset by the browser: nothing to report.
        let _ = handle(&mut socket, buf).await;
        socket.close();
        let _ = with_timeout(Duration::from_secs(2), socket.flush()).await;
    }
}

/// Reads one request and writes the response.
#[allow(
    clippy::large_stack_frames,
    reason = "awaited inside `web_task`, so the request buffer is part of its static future"
)]
async fn handle(socket: &mut TcpSocket<'_>, buf: &mut [u8]) -> Result<(), TcpError> {
    let mut head = [0u8; 1024];
    let mut len = 0;
    while len < head.len() && !http::header_complete(&head[..len]) {
        match socket.read(&mut head[len..]).await? {
            0 => return Ok(()), // closed before a full request
            n => len += n,
        }
    }
    let Some(request) = http::parse_request(&head[..len]) else {
        return respond(socket, "400 Bad Request", "text/plain", b"bad request").await;
    };
    if request.method != "GET" {
        return respond(socket, "405 Method Not Allowed", "text/plain", b"GET only").await;
    }
    let query = request.query;
    match request.path {
        "/" => {
            respond(
                socket,
                "200 OK",
                "text/html; charset=utf-8",
                PAGE.as_bytes(),
            )
            .await
        }
        "/latest.jpg" => match latest_frame(buf).await {
            Some(len) => respond(socket, "200 OK", "image/jpeg", &buf[..len]).await,
            None => respond(socket, "503 Service Unavailable", "text/plain", b"no frame").await,
        },
        "/api/status" => {
            let body = status_json();
            respond(socket, "200 OK", "application/json", body.as_bytes()).await
        }
        "/api/config" => {
            apply_config(query);
            let body = config_json();
            respond(socket, "200 OK", "application/json", body.as_bytes()).await
        }
        "/api/shoot" => {
            PHOTO_REQUEST.store(true, Ordering::Relaxed);
            respond(socket, "200 OK", "application/json", b"{}").await
        }
        "/api/photos" => {
            let body = photos_json(query).await;
            respond(socket, "200 OK", "application/json", body.as_bytes()).await
        }
        "/api/delete" => {
            let deleted = match http::query_param(query, "name").and_then(PhotoName::parse_str) {
                Some(name) => match STORE.lock().await.as_mut().map(|s| s.delete(name)) {
                    Some(Ok(())) => {
                        info!("web: deleted {name}");
                        true
                    }
                    _ => false,
                },
                None => false,
            };
            if deleted {
                respond(socket, "200 OK", "application/json", b"{}").await
            } else {
                respond(socket, "404 Not Found", "text/plain", b"no such photo").await
            }
        }
        path => {
            let name = path.strip_prefix("/photo/").and_then(PhotoName::parse_str);
            let len = match name {
                Some(name) => match STORE.lock().await.as_ref().map(|s| s.read(name, buf)) {
                    Some(Ok(len)) => Some(len),
                    _ => None,
                },
                None => None,
            };
            match len {
                Some(len) => respond(socket, "200 OK", "image/jpeg", &buf[..len]).await,
                None => respond(socket, "404 Not Found", "text/plain", b"not found").await,
            }
        }
    }
}

/// Asks the camera loop for a fresh frame and copies it into `out`.
async fn latest_frame(out: &mut [u8]) -> Option<usize> {
    let seen = LATEST.lock().await.as_ref().map_or(0, |l| l.seq);
    LATEST_WANTED.store(true, Ordering::Relaxed);
    let started = Instant::now();
    while started.elapsed() < Duration::from_secs(2) {
        Timer::after_millis(10).await;
        let latest = LATEST.lock().await;
        if let Some(l) = latest.as_ref()
            && l.seq != seen
        {
            out[..l.len].copy_from_slice(&l.data[..l.len]);
            return Some(l.len);
        }
    }
    None
}

fn apply_config(query: &str) {
    let num = |key| http::query_param(query, key).and_then(|v| v.parse::<u32>().ok());
    if let Some(v) = num("timelapse") {
        TIMELAPSE_S.store(v.min(86_400), Ordering::Relaxed);
    }
    if let Some(v) = num("motion") {
        MOTION_ON.store(v != 0, Ordering::Relaxed);
    }
    if let Some(v) = num("permille") {
        PERMILLE.store(v.clamp(1, 1000) as u16, Ordering::Relaxed);
    }
    if let Some(v) = num("threshold") {
        THRESHOLD.store(v.clamp(1, 255) as u8, Ordering::Relaxed);
    }
    if let Some(v) = num("gap") {
        MOTION_GAP_S.store(v.min(3600), Ordering::Relaxed);
    }
    if !query.is_empty() {
        info!("web: settings {query}");
    }
}

fn config_json() -> String {
    let mut s = String::new();
    let _ = write!(
        s,
        "{{\"timelapse\":{},\"motion\":{},\"permille\":{},\"threshold\":{},\"gap\":{}}}",
        TIMELAPSE_S.load(Ordering::Relaxed),
        MOTION_ON.load(Ordering::Relaxed),
        PERMILLE.load(Ordering::Relaxed),
        THRESHOLD.load(Ordering::Relaxed),
        MOTION_GAP_S.load(Ordering::Relaxed)
    );
    s
}

fn status_json() -> String {
    let fps = FPS_X10.load(Ordering::Relaxed);
    let mut s = String::new();
    let _ = write!(s, "{{\"time\":\"");
    if let Some(clock) = CLOCK.lock(Cell::get) {
        let _ = write!(s, "{} UTC", clock.now());
    }
    let _ = write!(s, "\",\"last\":\"");
    if let Some(name) = LAST_PHOTO.lock(Cell::get) {
        let _ = write!(s, "{name}");
    }
    let (card, photos) = match STORE.try_lock() {
        Ok(store) => (store.is_some(), store.as_ref().map_or(0, |s| s.photos())),
        // The camera loop is saving right now.
        Err(_) => (true, 0),
    };
    let _ = write!(
        s,
        "\",\"fps\":{}.{},\"motion_now\":{},\"saved\":[{},{},{}],\"card\":{card},\
         \"photos\":{photos},\"rssi\":{},\"heap\":{}}}",
        fps / 10,
        fps % 10,
        MOTION_NOW.load(Ordering::Relaxed),
        SAVED[0].load(Ordering::Relaxed),
        SAVED[1].load(Ordering::Relaxed),
        SAVED[2].load(Ordering::Relaxed),
        net::rssi().unwrap_or(0),
        esp_alloc::HEAP.free()
    );
    s
}

/// The newest photos (optionally of one kind) as JSON, newest first.
async fn photos_json(query: &str) -> String {
    let kind = http::query_param(query, "kind")
        .and_then(|k| Kind::ALL.into_iter().find(|kind| kind.name() == k));
    let limit = http::query_param(query, "limit")
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(60)
        .min(MAX_LIST);

    // Directory order is creation order: keep the last `limit` entries.
    let mut newest: Vec<(PhotoName, u32)> = Vec::new();
    let mut total = 0u32;
    if let Some(store) = STORE.lock().await.as_ref() {
        let _ = store.list(|name, size| {
            if kind.is_none_or(|k| name.kind() == k) {
                total += 1;
                if newest.len() == limit {
                    newest.remove(0);
                }
                newest.push((name, size));
            }
        });
    }
    let mut s = String::new();
    let _ = write!(s, "{{\"total\":{total},\"photos\":[");
    for (i, (name, size)) in newest.iter().rev().enumerate() {
        let comma = if i > 0 { "," } else { "" };
        let _ = write!(s, "{comma}{{\"name\":\"{name}\",\"size\":{size}}}");
    }
    s.push_str("]}");
    s
}

async fn respond(
    socket: &mut TcpSocket<'_>,
    status: &str,
    content_type: &str,
    body: &[u8],
) -> Result<(), TcpError> {
    let mut buf = [0u8; 192];
    let header = http::response_header(&mut buf, status, content_type, body.len())
        .expect("192 bytes hold any header written here");
    socket.write_all(header).await?;
    socket.write_all(body).await
}
