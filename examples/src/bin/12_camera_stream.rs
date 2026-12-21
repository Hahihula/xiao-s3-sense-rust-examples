//! Demo 12: camera web streamer (MJPEG over Wi-Fi).
//!
//! Connects to the network given at build time in `WIFI_SSID` /
//! `WIFI_PASSWORD` and serves a page on port 80 with the live camera view.
//! The browser shows an MJPEG stream (`multipart/x-mixed-replace`), the
//! classic "CameraWebServer" of the Arduino world. The page also has a
//! snapshot button and lets you change the frame size and JPEG quality.
//!
//! ```text
//! WIFI_SSID='my network' WIFI_PASSWORD='secret' cargo run --release --bin 12_camera_stream
//! ```
//!
//! HTTP API:
//! - `GET /`: the page
//! - `GET /stream`: the MJPEG stream (also works in VLC or ffplay)
//! - `GET /capture.jpg`: one fresh JPEG
//! - `GET /api/status`: frame size, quality, frame rate, viewers, ... as JSON
//! - `GET /api/config?size=vga&quality=12`: sizes `qvga`, `vga`, `svga`,
//!   `xga`, `hd`, `uxga`; quality 4 (best) to 63 (smallest)
//!
//! The camera task only captures while someone watches. Each frame is copied
//! from the capture buffer into a shared frame in PSRAM, and from there by
//! each connection into its own buffer, so a slow viewer doesn't hold up the
//! others. The U.FL antenna must be attached.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use core::{
    alloc::Layout,
    sync::atomic::{AtomicU8, AtomicU32, Ordering},
};

use embassy_executor::Spawner;
use embassy_net::{
    Stack,
    tcp::{Error as TcpError, TcpSocket},
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    mutex::Mutex,
    signal::Signal,
    watch::{Receiver, Watch},
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embedded_io_async::Write;
use esp_alloc::MemoryCapability;
use esp_backtrace as _;
use log::{info, warn};
use xiao_esp32s3_sense::{
    board,
    camera::{Camera, FrameSize, MAX_FRAME_BYTES},
    camera_pins,
};
use xiao_esp32s3_sense_app::{http, net};
use xiao_esp32s3_sense_examples::demo::halt;

esp_bootloader_esp_idf::esp_app_desc!();

const PAGE: &str = include_str!("../../assets/camera_stream.html");
/// Server tasks: a stream, the page and a snapshot can run at the same time.
const SERVERS: usize = 3;
/// A client whose data isn't acknowledged for this long is dropped.
const CLIENT_TIMEOUT: Duration = Duration::from_secs(10);
/// No frame for this long means the camera is stuck.
const FRAME_TIMEOUT: Duration = Duration::from_secs(5);
/// Largest frame passed on, as large as the camera's frame buffer.
const MAX_FRAME: usize = MAX_FRAME_BYTES;

const START_SIZE: FrameSize = FrameSize::Vga;
const START_QUALITY: u8 = 12;
/// Sizes the page may choose. QXGA frames don't fit the capture buffer
/// reliably.
const SIZES: [FrameSize; 6] = [
    FrameSize::Qvga,
    FrameSize::Vga,
    FrameSize::Svga,
    FrameSize::Xga,
    FrameSize::Hd,
    FrameSize::Uxga,
];

/// The latest frame, in PSRAM.
struct SharedFrame {
    data: &'static mut [u8],
    len: usize,
    seq: u32,
}

static FRAME: Mutex<CriticalSectionRawMutex, Option<SharedFrame>> = Mutex::new(None);
/// The sequence number of the latest frame, for the connections to wait on.
static NEW_FRAME: Watch<CriticalSectionRawMutex, u32, SERVERS> = Watch::new();
/// Connections waiting for frames; the camera task idles at 0.
static VIEWERS: AtomicU32 = AtomicU32::new(0);
/// Wakes the idle camera task.
static WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// A new frame size and quality for the camera task.
static CONFIG: Signal<CriticalSectionRawMutex, (FrameSize, u8)> = Signal::new();
/// The current settings and statistics, for the status page.
static SIZE: AtomicU8 = AtomicU8::new(1); // index into SIZES
static QUALITY: AtomicU8 = AtomicU8::new(START_QUALITY);
static FPS_X10: AtomicU32 = AtomicU32::new(0);
static FRAME_LEN: AtomicU32 = AtomicU32::new(0);
/// Stream restarts after a ring overflow, see `Camera::restarts`.
static RESTARTS: AtomicU32 = AtomicU32::new(0);

type FrameReceiver = Receiver<'static, CriticalSectionRawMutex, u32, SERVERS>;

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // The Wi-Fi driver needs about 60 KiB more internal RAM.
    xiao_esp32s3_sense_examples::start!(p, "Demo 12: camera web streamer", extra_heap = 96 * 1024);
    let psram = board::psram_heap(p.PSRAM);
    info!("PSRAM heap: {} KiB", psram / 1024);

    let sccb = match board::i2c_camera(p.I2C1, p.GPIO40, p.GPIO39) {
        Ok(i2c) => i2c,
        Err(e) => halt("camera I2C init failed", e).await,
    };
    let camera = match Camera::new(
        p.LCD_CAM,
        p.DMA_CH0,
        camera_pins!(p),
        sccb,
        START_SIZE,
        START_QUALITY,
    )
    .await
    {
        Ok(camera) => camera,
        Err(e) => halt("camera init failed", e).await,
    };
    let (w, h) = START_SIZE.size();
    info!("OV3660 ready: {w} x {h} JPEG, quality {START_QUALITY}");
    SIZE.store(size_index(START_SIZE), Ordering::Relaxed);
    *FRAME.lock().await = Some(SharedFrame {
        data: psram_buffer(MAX_FRAME),
        len: 0,
        seq: 0,
    });
    spawner.spawn(camera_task(camera).expect("spawn camera task"));

    let Some(stack) = net::start_wifi_from_env(&spawner, p.WIFI) else {
        halt(
            "no Wi-Fi",
            "rebuild with WIFI_SSID=<name> WIFI_PASSWORD=<password>",
        )
        .await
    };
    info!("Waiting for DHCP...");
    stack.wait_config_up().await;
    net::print_config(stack);

    for _ in 0..SERVERS {
        let frames = NEW_FRAME.receiver().expect("one receiver per server");
        spawner.spawn(web_task(stack, frames, psram_buffer(MAX_FRAME)).expect("spawn web task"));
    }
    if let Some(config) = stack.config_v4() {
        info!("Open http://{}/ in a browser", config.address.address());
    }

    loop {
        Timer::after(Duration::from_secs(10)).await;
        let fps = FPS_X10.load(Ordering::Relaxed);
        info!(
            "{} viewer(s) | {}.{} frames/s, {} KiB/frame, {} stream restarts | RSSI {} dBm | free heap {} KiB",
            VIEWERS.load(Ordering::Relaxed),
            fps / 10,
            fps % 10,
            FRAME_LEN.load(Ordering::Relaxed) / 1024,
            RESTARTS.load(Ordering::Relaxed),
            net::rssi().unwrap_or(0),
            esp_alloc::HEAP.free() / 1024
        );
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

fn size_index(size: FrameSize) -> u8 {
    SIZES.iter().position(|&s| s == size).unwrap_or(0) as u8
}

fn current_size() -> FrameSize {
    SIZES[usize::from(SIZE.load(Ordering::Relaxed)).min(SIZES.len() - 1)]
}

/// Captures frames while there are viewers and publishes them in [`FRAME`].
#[allow(
    clippy::large_stack_frames,
    reason = "the capture future lives in the task's static future"
)]
#[embassy_executor::task]
async fn camera_task(mut camera: Camera<'static>) {
    let mut seq = 0u32;
    let mut window = Instant::now();
    let mut window_frames = 0u32;
    loop {
        if VIEWERS.load(Ordering::Relaxed) == 0 {
            FPS_X10.store(0, Ordering::Relaxed);
            while VIEWERS.load(Ordering::Relaxed) == 0 {
                WAKE.wait().await;
            }
            window = Instant::now();
            window_frames = 0;
        }
        if let Some((size, quality)) = CONFIG.try_take() {
            match camera.configure(size, quality) {
                Ok(()) => {
                    let (w, h) = size.size();
                    info!("camera: now {w} x {h}, quality {quality}");
                }
                Err(e) => warn!("camera: configuration failed: {e:?}"),
            }
        }

        let jpeg = match camera.capture().await {
            Ok(jpeg) => jpeg,
            Err(e) => {
                warn!("camera: capture failed: {e:?}");
                Timer::after_millis(100).await;
                continue;
            }
        };
        if jpeg.len() > MAX_FRAME {
            warn!(
                "camera: frame of {} KiB is too large, skipped",
                jpeg.len() / 1024
            );
            continue;
        }
        seq = seq.wrapping_add(1);
        if let Some(frame) = FRAME.lock().await.as_mut() {
            frame.data[..jpeg.len()].copy_from_slice(jpeg);
            frame.len = jpeg.len();
            frame.seq = seq;
        }
        FRAME_LEN.store(jpeg.len() as u32, Ordering::Relaxed);
        RESTARTS.store(camera.restarts(), Ordering::Relaxed);
        NEW_FRAME.sender().send(seq);

        window_frames += 1;
        let elapsed = window.elapsed().as_millis();
        if elapsed >= 2000 {
            FPS_X10.store(
                (u64::from(window_frames) * 10_000 / elapsed) as u32,
                Ordering::Relaxed,
            );
            window = Instant::now();
            window_frames = 0;
        }
    }
}

/// Counts a connection as a viewer while it lives, which keeps the camera
/// running.
struct Viewer;

impl Viewer {
    fn new() -> Self {
        if VIEWERS.fetch_add(1, Ordering::Relaxed) == 0 {
            WAKE.signal(());
        }
        Self
    }
}

impl Drop for Viewer {
    fn drop(&mut self) {
        VIEWERS.fetch_sub(1, Ordering::Relaxed);
    }
}

/// Why waiting for a frame failed.
#[derive(Debug)]
enum StreamError {
    Tcp(TcpError),
    /// No new frame within [`FRAME_TIMEOUT`].
    NoFrame,
}

impl From<TcpError> for StreamError {
    fn from(e: TcpError) -> Self {
        Self::Tcp(e)
    }
}

/// Waits for a frame newer than `after`, copies it into `out` and returns
/// its sequence number and length.
async fn next_frame(
    frames: &mut FrameReceiver,
    after: u32,
    out: &mut [u8],
) -> Result<(u32, usize), StreamError> {
    with_timeout(FRAME_TIMEOUT, frames.changed_and(|&seq| seq != after))
        .await
        .map_err(|_| StreamError::NoFrame)?;
    let guard = FRAME.lock().await;
    let frame = guard.as_ref().ok_or(StreamError::NoFrame)?;
    out[..frame.len].copy_from_slice(&frame.data[..frame.len]);
    Ok((frame.seq, frame.len))
}

/// The sequence number of the latest frame, so a snapshot waits for a newer
/// one.
async fn latest_seq() -> u32 {
    FRAME.lock().await.as_ref().map_or(0, |f| f.seq)
}

/// Accepts connections on port 80 and answers them, one at a time.
#[allow(
    clippy::large_stack_frames,
    reason = "the socket buffers live in the task's future, which embassy keeps in a static pool"
)]
#[embassy_executor::task(pool_size = SERVERS)]
async fn web_task(stack: Stack<'static>, mut frames: FrameReceiver, buf: &'static mut [u8]) -> ! {
    let mut rx = [0u8; 1024];
    let mut tx = [0u8; 8192];
    loop {
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
        socket.set_timeout(Some(CLIENT_TIMEOUT));
        if let Err(e) = socket.accept(80).await {
            warn!("accept failed: {e:?}");
            continue;
        }
        match handle(&mut socket, &mut frames, buf).await {
            Ok(()) | Err(StreamError::Tcp(TcpError::ConnectionReset)) => {}
            Err(e) => warn!("connection error: {e:?}"),
        }
        socket.close();
        let _ = with_timeout(Duration::from_secs(2), socket.flush()).await;
    }
}

/// Reads one request and writes the response.
#[allow(
    clippy::large_stack_frames,
    reason = "awaited inside `web_task`, so the request buffer is part of its static future"
)]
async fn handle(
    socket: &mut TcpSocket<'_>,
    frames: &mut FrameReceiver,
    buf: &mut [u8],
) -> Result<(), StreamError> {
    let mut head = [0u8; 1024];
    let mut len = 0;
    while len < head.len() && !http::header_complete(&head[..len]) {
        match socket.read(&mut head[len..]).await? {
            0 => return Ok(()), // closed before a full request
            n => len += n,
        }
    }

    let Some(request) = http::parse_request(&head[..len]) else {
        return Ok(respond(socket, "400 Bad Request", "text/plain", b"bad request").await?);
    };
    match (request.method, request.path) {
        ("GET", "/") => Ok(respond(
            socket,
            "200 OK",
            "text/html; charset=utf-8",
            PAGE.as_bytes(),
        )
        .await?),
        ("GET", "/stream") => stream(socket, frames, buf).await,
        ("GET", "/capture.jpg") => {
            let _viewer = Viewer::new();
            let (_, len) = next_frame(frames, latest_seq().await, buf).await?;
            info!("web: snapshot, {} KiB", len / 1024);
            Ok(respond(socket, "200 OK", "image/jpeg", &buf[..len]).await?)
        }
        ("GET", "/api/status") => Ok(status(socket).await?),
        ("GET", "/api/config") => {
            let size = http::query_param(request.query, "size")
                .and_then(FrameSize::from_name)
                .filter(|s| SIZES.contains(s))
                .unwrap_or_else(current_size);
            let quality = http::query_param(request.query, "quality")
                .and_then(|q| q.parse::<u8>().ok())
                .map_or(QUALITY.load(Ordering::Relaxed), |q| q.clamp(4, 63));
            SIZE.store(size_index(size), Ordering::Relaxed);
            QUALITY.store(quality, Ordering::Relaxed);
            CONFIG.signal((size, quality));
            Ok(status(socket).await?)
        }
        _ => Ok(respond(socket, "404 Not Found", "text/plain", b"not found").await?),
    }
}

/// Sends frames as an MJPEG stream until the client goes away.
async fn stream(
    socket: &mut TcpSocket<'_>,
    frames: &mut FrameReceiver,
    buf: &mut [u8],
) -> Result<(), StreamError> {
    let _viewer = Viewer::new();
    let mut header = [0u8; 128];
    socket
        .write_all(http::mjpeg_header(&mut header).expect("fits"))
        .await?;
    info!(
        "web: stream started ({} viewer(s))",
        VIEWERS.load(Ordering::Relaxed)
    );
    let started = Instant::now();
    let mut sent = 0u32;
    let mut seq = 0;
    let result = loop {
        let (new_seq, len) = match next_frame(frames, seq, buf).await {
            Ok(frame) => frame,
            Err(e) => break Err(e),
        };
        seq = new_seq;
        let part = http::mjpeg_part_header(&mut header, len).expect("fits");
        let written = async {
            socket.write_all(part).await?;
            socket.write_all(&buf[..len]).await?;
            socket.write_all(b"\r\n").await
        }
        .await;
        if let Err(e) = written {
            break Err(e.into());
        }
        sent += 1;
    };
    let secs = started.elapsed().as_secs().max(1);
    info!(
        "web: stream ended after {sent} frames in {secs} s ({} frames/s)",
        u64::from(sent) / secs
    );
    result
}

/// Answers with the settings and statistics as JSON.
async fn status(socket: &mut TcpSocket<'_>) -> Result<(), TcpError> {
    let size = current_size();
    let (w, h) = size.size();
    let fps = FPS_X10.load(Ordering::Relaxed);
    let mut json = [0u8; 256];
    let body = http::format(
        &mut json,
        format_args!(
            "{{\"size\":\"{}\",\"width\":{w},\"height\":{h},\"quality\":{},\"fps\":{}.{},\
             \"frame\":{},\"viewers\":{},\"rssi\":{},\"heap\":{},\"uptime\":{}}}",
            size.name(),
            QUALITY.load(Ordering::Relaxed),
            fps / 10,
            fps % 10,
            FRAME_LEN.load(Ordering::Relaxed),
            VIEWERS.load(Ordering::Relaxed),
            net::rssi().unwrap_or(0),
            esp_alloc::HEAP.free(),
            Instant::now().as_secs()
        ),
    )
    .unwrap_or(b"{}");
    respond(socket, "200 OK", "application/json", body).await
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
