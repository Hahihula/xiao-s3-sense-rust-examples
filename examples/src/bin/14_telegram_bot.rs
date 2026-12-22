//! Demo 14: Telegram camera bot.
//!
//! The camera streams 640 x 480 JPEG frames and runs the motion detector of
//! demo 13 on each of them. A Telegram bot (long polling over HTTPS, see
//! `https` and `telegram`) takes the commands and sends the pictures:
//!
//! - `/photo`: a picture now (BOOT does the same)
//! - `/timelapse 60`: a picture every 60 s, the first right away (`0` = off)
//! - `/motion`: a picture when something moves, at most one per 10 s;
//!   `/motion 30` also sets the sensitivity (changed area in ‰, default 15)
//! - `/lowpower`: motion pictures with the radio off in between (see below);
//!   `/lowpower 30` also sets the sensitivity
//! - `/stop`: time-lapse, motion and low-power mode off
//! - `/status`: modes, frame rate, photos sent, Wi-Fi, heap, uptime
//!
//! In low-power mode the bot stays online for a minute after the last command,
//! then disconnects from Wi-Fi and powers the radio down. The camera keeps
//! watching. When something moves it takes a burst of pictures, the radio
//! comes back, the bot sends them, answers the commands that arrived in the
//! meantime (so `/stop` works, but only then) and switches the radio off
//! again. BOOT wakes it too.
//!
//! Only the chat in `TELEGRAM_CHAT_ID` controls the camera and gets the
//! pictures. Without it, the bot answers every message with that chat's id,
//! so you can find yours: message the bot, rebuild with the id.
//!
//! ```text
//! WIFI_SSID='my network' WIFI_PASSWORD='secret' TELEGRAM_TOKEN='123:abc' \
//!     TELEGRAM_CHAT_ID=5551234 cargo run --release --bin 14_telegram_bot
//! ```
//!
//! The token is part of every request path; it is never logged. The bot
//! waits for NTP before its first request: certificate dates are checked,
//! which a self-test at start-up confirms (see `check_expiry_enforced`).

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

extern crate alloc;

use alloc::{format, string::String};
use core::{
    alloc::Layout,
    cell::Cell,
    fmt::Write as _,
    sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering},
};

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_net::Stack;
use embassy_sync::{
    blocking_mutex::{Mutex as BlockingMutex, raw::CriticalSectionRawMutex},
    channel::Channel,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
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
};
use xiao_esp32s3_sense_app::{
    https::{self, HttpsClient},
    net::{self, Clock, NTP_SERVER, RadioSwitch},
    photos::Kind,
    telegram::{
        self, COMMANDS_JSON, Command, Message, PHOTO_CONTENT_TYPE, PHOTO_FORM_TAIL, parse_command,
        parse_updates, photo_form_head, send_message_body,
    },
    time::DateTime,
};
use xiao_esp32s3_sense_examples::demo::halt;

esp_bootloader_esp_idf::esp_app_desc!();

const HOST: &str = "api.telegram.org";
/// The bot token from @BotFather, set at build time.
const TOKEN: Option<&str> = option_env!("TELEGRAM_TOKEN");
/// The chat that controls the camera, set at build time.
const CHAT_ID: Option<&str> = option_env!("TELEGRAM_CHAT_ID");

const FRAME_SIZE: FrameSize = FrameSize::Vga;
const QUALITY: u8 = 12;
/// Brightness map size for frames up to UXGA (200 x 150 blocks).
const MAP_BYTES: usize = 200 * 150;
/// Statistics interval on the console.
const STATS_EVERY: Duration = Duration::from_secs(10);
/// Motion pictures at most this often.
const MOTION_GAP: Duration = Duration::from_secs(10);
/// Low-power mode: pictures per burst, and the time between them. They wait in
/// [`READY`] while Wi-Fi connects.
const BURST_PICTURES: u8 = 4;
const BURST_GAP: Duration = Duration::from_secs(1);
/// Low-power mode: from the start of a burst to the next, so that constant
/// motion doesn't keep the radio on.
const BURST_EVERY: Duration = Duration::from_secs(30);
/// Low-power mode: how long the bot stays online after a command.
const AWAKE: Duration = Duration::from_secs(60);
/// Low-power mode: how long to wait for the network after switching the radio
/// on, and how long the radio then stays off before the next attempt.
const WAKE_TIMEOUT: Duration = Duration::from_secs(60);
const WAKE_RETRY: Duration = Duration::from_secs(300);
/// Low-power mode: upload attempts per picture.
const LOW_POWER_ATTEMPTS: u8 = 3;
/// Picture buffers (in PSRAM, [`MAX_FRAME_BYTES`] each).
const PICTURES: usize = BURST_PICTURES as usize;
/// `/timelapse` without a number.
const DEFAULT_TIMELAPSE_S: u32 = 60;
/// Telegram allows about one message per second and chat; keep well below.
const MIN_TIMELAPSE_S: u32 = 10;
/// How long Telegram may hold a `getUpdates` request open.
const POLL_S: u64 = 25;
/// Messages sent this long before the bot started are skipped (they were
/// queued while the camera was off).
const STALE_S: u64 = 120;
/// The clock is re-synced with NTP this often.
const CLOCK_RESYNC: Duration = Duration::from_secs(6 * 3600);
/// Room for API answers (a few updates, or a sent photo's description).
const RESPONSE_BYTES: usize = 32 * 1024;

// Modes, set by the bot.
/// Seconds between time-lapse pictures, 0 = off.
static TIMELAPSE_S: AtomicU32 = AtomicU32::new(0);
static MOTION_ON: AtomicBool = AtomicBool::new(false);
/// Low-power mode. It has its own motion pictures: `MOTION_ON` and the
/// time-lapse are off meanwhile.
static LOW_POWER: AtomicBool = AtomicBool::new(false);
/// Sensitivity: changed area in ‰.
static PERMILLE: AtomicU16 = AtomicU16::new(15);
/// A picture was asked for (`/photo` or BOOT).
static PHOTO_REQUEST: AtomicBool = AtomicBool::new(false);

// State for `/status`.
static FPS_X10: AtomicU32 = AtomicU32::new(0);
static MOTION_NOW: AtomicU16 = AtomicU16::new(0);
static SENT: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];
static FAILED: AtomicU32 = AtomicU32::new(0);
/// Pictures not taken because all buffers were waiting to be sent.
static SKIPPED: AtomicU32 = AtomicU32::new(0);
/// Wall clock, once NTP has answered.
static CLOCK: BlockingMutex<CriticalSectionRawMutex, Cell<Option<Clock>>> =
    BlockingMutex::new(Cell::new(None));

/// A picture on its way to the chat.
struct Picture {
    /// In PSRAM.
    data: &'static mut [u8],
    len: usize,
    kind: Kind,
    permille: u16,
    taken: Instant,
}

/// Empty buffers. The camera only ever `try_receive`s one, so it never waits.
static FREE: Channel<CriticalSectionRawMutex, &'static mut [u8], PICTURES> = Channel::new();
/// Pictures waiting for the bot to send them, oldest first.
static READY: Channel<CriticalSectionRawMutex, Picture, PICTURES> = Channel::new();

/// Hands a picture's buffer back to the camera.
fn free(buffer: &'static mut [u8]) {
    // There are only as many buffers as the channel has room for.
    let _ = FREE.try_send(buffer);
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // Wi-Fi needs about 60 KiB of internal RAM, Mbed TLS about 40 KiB per
    // connection plus its context. The extra heap is a static array: what
    // it and the camera's DMA ring take is missing from the main stack, so
    // don't make it larger than needed (160 KiB left a 13 KiB stack).
    xiao_esp32s3_sense_examples::start!(p, "Demo 14: Telegram camera bot", extra_heap = 112 * 1024);
    let psram = board::psram_heap(p.PSRAM);
    info!("PSRAM heap: {} KiB", psram / 1024);

    let Some(token) = TOKEN.filter(|t| !t.is_empty()) else {
        halt(
            "this demo needs a bot token",
            "set TELEGRAM_TOKEN (from @BotFather)",
        )
        .await;
    };
    check_token(token);
    let owner = match CHAT_ID.map(str::trim).filter(|s| !s.is_empty()) {
        Some(id) => match id.parse::<i64>() {
            Ok(id) => {
                info!("Controlled from chat {id}");
                Some(id)
            }
            Err(_) => halt("TELEGRAM_CHAT_ID is not a number", id).await,
        },
        None => {
            info!("TELEGRAM_CHAT_ID not set: the bot only tells each chat its id");
            None
        }
    };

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
    info!("Camera: {w} x {h}, quality {QUALITY}. BOOT sends a photo");
    for _ in 0..PICTURES {
        free(psram_buffer(MAX_FRAME_BYTES));
    }
    spawner.spawn(button_task(BootButton::new(p.GPIO0)).expect("spawn button task"));

    let Some((stack, radio)) = net::start_switchable_wifi_from_env(&spawner, p.WIFI) else {
        halt("this demo needs Wi-Fi", "set WIFI_SSID / WIFI_PASSWORD").await;
    };
    let client = HttpsClient::new(stack, p.RNG, p.ADC1, p.SHA, p.RSA, p.AES);
    let bot = Bot {
        client,
        buf: psram_buffer(RESPONSE_BYTES),
        token,
        owner,
        awake_until: Instant::now(),
    };
    spawner.spawn(bot_task(stack, radio, bot).expect("spawn bot task"));

    camera_loop(&mut camera).await
}

/// Warns if `token` doesn't look like `123456789:AAH...` (what @BotFather
/// hands out); Telegram answers such paths with 404. Only the shape is
/// logged, never the token.
fn check_token(token: &str) {
    let Some((id, secret)) = token.split_once(':') else {
        warn!(
            "TELEGRAM_TOKEN has no ':' ({} chars); expected <bot id>:<secret>",
            token.len()
        );
        return;
    };
    let id_ok = !id.is_empty() && id.bytes().all(|b| b.is_ascii_digit());
    let secret_ok = secret.len() >= 30
        && secret
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-');
    if !id_ok || !secret_ok {
        warn!(
            "TELEGRAM_TOKEN looks malformed: id part {} chars ({}), secret part {} chars ({}){}",
            id.len(),
            if id_ok { "digits" } else { "not all digits" },
            secret.len(),
            if secret_ok {
                "ok"
            } else {
                "bad characters or too short"
            },
            if token.starts_with("bot") {
                "; drop the leading \"bot\""
            } else {
                ""
            }
        );
    }
}

/// Paces the pictures of low-power mode: bursts of [`BURST_PICTURES`],
/// [`BURST_GAP`] apart, starting at most every [`BURST_EVERY`].
#[derive(Default)]
struct Burst {
    started: Option<Instant>,
    last: Option<Instant>,
    count: u8,
}

impl Burst {
    /// Whether to take a picture of the motion at `now`; counts it if so.
    fn due(&mut self, now: Instant) -> bool {
        if self.started.is_none_or(|t| now - t >= BURST_EVERY) {
            self.started = Some(now);
            self.count = 0;
        }
        if self.count >= BURST_PICTURES || self.last.is_some_and(|t| now - t < BURST_GAP) {
            return false;
        }
        self.last = Some(now);
        self.count += 1;
        true
    }
}

/// Captures frames, detects motion and hands pictures to the bot, forever.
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

    let mut timelapse_s = 0;
    let mut next_timelapse = Instant::now();
    let mut last_motion_photo: Option<Instant> = None;
    let mut burst = Burst::default();

    let mut stats_since = Instant::now();
    let mut frames = 0u32;
    let mut max_permille = 0u16;
    let mut bad = 0u32;
    loop {
        let frame = match camera.capture_frame().await {
            Ok(frame) => frame.jpeg,
            Err(e) => {
                warn!("capture failed: {e:?}");
                continue;
            }
        };
        frames += 1;

        let config = MotionConfig {
            min_changed_permille: PERMILLE.load(Ordering::Relaxed),
            ..detector.config()
        };
        if config != detector.config() {
            detector.set_config(config);
        }
        let interval = TIMELAPSE_S.load(Ordering::Relaxed);
        if interval != timelapse_s {
            // A new interval starts with a picture right away.
            timelapse_s = interval;
            next_timelapse = Instant::now();
        }

        // The detector keeps learning the background while motion is off,
        // so `/motion` works at once.
        let motion = match mapper.luma_map(frame, &mut map) {
            Ok(size) => detector.update(&map, size),
            Err(e) => {
                bad += 1;
                warn!("frame not decodable: {e:?} ({} bytes)", frame.len());
                continue;
            }
        };
        max_permille = max_permille.max(motion.permille);
        MOTION_NOW.store(motion.permille, Ordering::Relaxed);

        let now = Instant::now();
        let kind = if PHOTO_REQUEST.swap(false, Ordering::Relaxed) {
            Some(Kind::Photo)
        } else if motion.detected && LOW_POWER.load(Ordering::Relaxed) && burst.due(now) {
            Some(Kind::Motion)
        } else if motion.detected
            && MOTION_ON.load(Ordering::Relaxed)
            && last_motion_photo.is_none_or(|t| now - t >= MOTION_GAP)
        {
            last_motion_photo = Some(now);
            Some(Kind::Motion)
        } else if timelapse_s > 0 && now >= next_timelapse {
            next_timelapse = now + Duration::from_secs(u64::from(timelapse_s));
            Some(Kind::Timelapse)
        } else {
            None
        };
        if let Some(kind) = kind
            && !post(kind, frame, motion.permille)
        {
            if kind == Kind::Photo {
                // Asked for: try again with the next frame.
                PHOTO_REQUEST.store(true, Ordering::Relaxed);
            } else {
                SKIPPED.fetch_add(1, Ordering::Relaxed);
                info!(
                    "{} picture skipped: {PICTURES} others are waiting to be sent",
                    kind.name()
                );
            }
        }

        let elapsed = stats_since.elapsed();
        if elapsed >= STATS_EVERY {
            let fps_x10 = (u64::from(frames) * 10_000 / elapsed.as_millis().max(1)) as u32;
            FPS_X10.store(fps_x10, Ordering::Relaxed);
            info!(
                "{}.{} frames/s | motion up to {} \u{2030} | {} bad frames | sent T{} M{} P{} | stream restarts {}",
                fps_x10 / 10,
                fps_x10 % 10,
                max_permille,
                bad,
                SENT[0].load(Ordering::Relaxed),
                SENT[1].load(Ordering::Relaxed),
                SENT[2].load(Ordering::Relaxed),
                camera.restarts()
            );
            stats_since = Instant::now();
            frames = 0;
            max_permille = 0;
            bad = 0;
        }
    }
}

/// Queues `jpeg` for the bot. `false` if all buffers are in use.
fn post(kind: Kind, jpeg: &[u8], permille: u16) -> bool {
    let Ok(data) = FREE.try_receive() else {
        return false;
    };
    data[..jpeg.len()].copy_from_slice(jpeg);
    let picture = Picture {
        data,
        len: jpeg.len(),
        kind,
        permille,
        taken: Instant::now(),
    };
    // There is room: `READY` holds as many pictures as there are buffers.
    READY.try_send(picture).is_ok()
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

/// The bot's connection to the API.
struct Bot {
    client: HttpsClient,
    /// API answers land here.
    buf: &'static mut [u8],
    token: &'static str,
    /// The chat in `TELEGRAM_CHAT_ID`.
    owner: Option<i64>,
    /// In low-power mode the radio stays on until then.
    awake_until: Instant,
}

impl Bot {
    /// Calls API `method` (it may carry a query) and checks the answer's
    /// `ok`; the answer is in `self.buf`, its length is returned. Without a
    /// body it is a GET, else a POST.
    async fn call(
        &mut self,
        method: &str,
        content_type: &str,
        body: &[&[u8]],
        timeout: Duration,
    ) -> Result<usize, String> {
        let path = format!("/bot{}/{method}", self.token);
        let verb = if body.is_empty() { "GET" } else { "POST" };
        match self
            .client
            .request(verb, HOST, &path, content_type, body, timeout, self.buf)
            .await
        {
            Ok((_, len)) => {
                let text = core::str::from_utf8(&self.buf[..len]).unwrap_or("");
                telegram::check(text).map(|()| len)
            }
            Err(e) => Err(format!("{e:?}")),
        }
    }

    async fn send_text(&mut self, chat_id: i64, text: &str) {
        let body = send_message_body(chat_id, text);
        if let Err(e) = self
            .call(
                "sendMessage",
                "application/json",
                &[body.as_bytes()],
                Duration::from_secs(0),
            )
            .await
        {
            warn!("sendMessage failed: {e}");
        }
    }

    /// Sends `picture` to the owner's chat and frees its buffer.
    #[allow(
        clippy::large_stack_frames,
        reason = "part of the bot task's future, which embassy keeps in a static pool"
    )]
    async fn send_photo(&mut self, picture: Picture) {
        let kind = picture.kind;
        let Some(owner) = self.owner else {
            info!(
                "{} picture dropped: no TELEGRAM_CHAT_ID to send it to",
                kind.name()
            );
            free(picture.data);
            return;
        };
        let mut caption = match kind {
            Kind::Photo => String::from("\u{1f4f7} Photo"),
            Kind::Timelapse => String::from("\u{23f1} Time-lapse"),
            Kind::Motion => format!(
                "\u{1f3c3} Motion: {} \u{2030} of the picture changed",
                picture.permille
            ),
        };
        if let Some(clock) = CLOCK.lock(Cell::get) {
            // When it was taken: in low-power mode that is a while ago.
            let taken = clock.unix() - picture.taken.elapsed().as_secs();
            let _ = write!(caption, "\n{}", DateTime::from_unix(taken));
        }
        let head = photo_form_head(owner, &caption);
        let jpeg = &picture.data[..picture.len];
        let parts = [head.as_bytes(), jpeg, PHOTO_FORM_TAIL.as_bytes()];
        // Nobody can ask again for a picture taken while the bot was offline.
        let mut attempts = if LOW_POWER.load(Ordering::Relaxed) {
            LOW_POWER_ATTEMPTS
        } else {
            1
        };
        loop {
            let t0 = Instant::now();
            let result = self
                .call(
                    "sendPhoto",
                    PHOTO_CONTENT_TYPE,
                    &parts,
                    Duration::from_secs(30),
                )
                .await;
            attempts -= 1;
            match result {
                Ok(_) => {
                    SENT[kind.index()].fetch_add(1, Ordering::Relaxed);
                    info!(
                        "{} picture sent: {} KiB in {} ms",
                        kind.name(),
                        jpeg.len() / 1024,
                        t0.elapsed().as_millis()
                    );
                    break;
                }
                Err(e) => {
                    warn!("sendPhoto failed: {e} ({attempts} attempts left)");
                    if attempts == 0 {
                        FAILED.fetch_add(1, Ordering::Relaxed);
                        break;
                    }
                    Timer::after(Duration::from_secs(2)).await;
                }
            }
        }
        free(picture.data);
    }

    /// Answers one message.
    #[allow(
        clippy::large_stack_frames,
        reason = "part of the bot task's future, which embassy keeps in a static pool"
    )]
    async fn handle(&mut self, message: Message) {
        let Some(text) = message.text else {
            return;
        };
        let chat = message.chat_id;
        let Some(owner) = self.owner else {
            info!("message from chat {chat}: telling it its id");
            let reply = format!(
                "This camera isn't paired with a chat yet. Your chat id is {chat}.\n\
                 Rebuild the firmware with TELEGRAM_CHAT_ID={chat} to control it from here."
            );
            self.send_text(chat, &reply).await;
            return;
        };
        if chat != owner {
            warn!("ignored a message from chat {chat} (not TELEGRAM_CHAT_ID)");
            return;
        }
        // Low-power mode: stay online for the next command.
        self.awake_until = Instant::now() + AWAKE;
        let command = parse_command(&text).unwrap_or(Command::Help);
        info!(
            "command from {}: {command:?}",
            message.from.as_deref().unwrap_or("?")
        );
        let reply = match command {
            Command::Help => String::from(
                "XIAO ESP32-S3 Sense camera\n\
                 /photo - a photo now\n\
                 /timelapse 60 - a photo every 60 s (0 = off)\n\
                 /motion - a photo when something moves; /motion 30 = less sensitive\n\
                 /lowpower - motion photos with Wi-Fi off in between; /lowpower 30 = less sensitive\n\
                 /stop - time-lapse, motion and low-power mode off\n\
                 /status - what the camera is doing",
            ),
            Command::Photo => {
                PHOTO_REQUEST.store(true, Ordering::Relaxed);
                return; // the picture is the answer
            }
            Command::Timelapse(seconds) => match seconds.unwrap_or(DEFAULT_TIMELAPSE_S) {
                0 => {
                    TIMELAPSE_S.store(0, Ordering::Relaxed);
                    String::from("Time-lapse off.")
                }
                s if !(MIN_TIMELAPSE_S..=86_400).contains(&s) => {
                    format!("The interval must be {MIN_TIMELAPSE_S} to 86400 s (or 0 = off).")
                }
                s => {
                    LOW_POWER.store(false, Ordering::Relaxed);
                    TIMELAPSE_S.store(s, Ordering::Relaxed);
                    format!("Time-lapse on: a photo every {s} s, the first one now.")
                }
            },
            Command::Motion(Some(p)) | Command::LowPower(Some(p)) if !(1..=1000).contains(&p) => {
                String::from("The sensitivity is the changed area in \u{2030}: 1 to 1000.")
            }
            Command::Motion(permille) => {
                if let Some(p) = permille {
                    PERMILLE.store(p, Ordering::Relaxed);
                }
                LOW_POWER.store(false, Ordering::Relaxed);
                MOTION_ON.store(true, Ordering::Relaxed);
                format!(
                    "Motion alerts on: a photo when {} \u{2030} of the picture changes, \
                     at most one every {} s.",
                    PERMILLE.load(Ordering::Relaxed),
                    MOTION_GAP.as_secs()
                )
            }
            Command::LowPower(permille) => {
                if let Some(p) = permille {
                    PERMILLE.store(p, Ordering::Relaxed);
                }
                TIMELAPSE_S.store(0, Ordering::Relaxed);
                MOTION_ON.store(false, Ordering::Relaxed);
                LOW_POWER.store(true, Ordering::Relaxed);
                format!(
                    "Low-power motion capture on; time-lapse and /motion are off. Wi-Fi goes \
                     off {} s after your last command and comes back when {} \u{2030} of the \
                     picture changes, to send up to {BURST_PICTURES} photos.\n\
                     While it is off I can't answer: commands, also /stop, wait until the next \
                     motion or a press of BOOT.",
                    AWAKE.as_secs(),
                    PERMILLE.load(Ordering::Relaxed)
                )
            }
            Command::Stop => {
                TIMELAPSE_S.store(0, Ordering::Relaxed);
                MOTION_ON.store(false, Ordering::Relaxed);
                LOW_POWER.store(false, Ordering::Relaxed);
                String::from("Time-lapse, motion alerts and low-power mode off.")
            }
            Command::Status => status(),
            Command::Unknown => String::from("I don't know that command. /help lists mine."),
        };
        self.send_text(chat, &reply).await;
    }

    /// Whether low-power mode wants the radio off now.
    fn sleep_due(&self) -> bool {
        LOW_POWER.load(Ordering::Relaxed) && Instant::now() >= self.awake_until && READY.is_empty()
    }
}

/// Low-power mode: powers the radio down until the camera has a picture, then
/// connects again. Pictures wait in [`READY`] if the network is unreachable.
async fn sleep_until_picture(stack: Stack<'static>, radio: &mut RadioSwitch) {
    info!("low power: radio off until something moves");
    radio.off().await;
    loop {
        READY.ready_to_receive().await;
        let t0 = Instant::now();
        info!("low power: picture taken, connecting");
        radio.on();
        if with_timeout(WAKE_TIMEOUT, stack.wait_config_up())
            .await
            .is_ok()
        {
            info!("low power: online after {} ms", t0.elapsed().as_millis());
            return;
        }
        warn!(
            "low power: no network, radio off, next attempt in {} s",
            WAKE_RETRY.as_secs()
        );
        radio.off().await;
        Timer::after(WAKE_RETRY).await;
    }
}

/// The `/status` answer.
#[allow(
    clippy::large_stack_frames,
    reason = "about 1 KiB of formatting state, short-lived, nothing awaits inside"
)]
fn status() -> String {
    let mut s = String::new();
    match TIMELAPSE_S.load(Ordering::Relaxed) {
        0 => s.push_str("Time-lapse: off\n"),
        t => {
            let _ = writeln!(s, "Time-lapse: every {t} s");
        }
    }
    let low_power = LOW_POWER.load(Ordering::Relaxed);
    if low_power {
        s.push_str("Low power: on, Wi-Fi off between motions\n");
    }
    if low_power || MOTION_ON.load(Ordering::Relaxed) {
        let _ = writeln!(
            s,
            "Motion: on at {} \u{2030} (now {} \u{2030})",
            PERMILLE.load(Ordering::Relaxed),
            MOTION_NOW.load(Ordering::Relaxed)
        );
    } else {
        s.push_str("Motion: off\n");
    }
    let fps = FPS_X10.load(Ordering::Relaxed);
    let (w, h) = FRAME_SIZE.size();
    let _ = writeln!(s, "Camera: {w} x {h}, {}.{} frames/s", fps / 10, fps % 10);
    let _ = writeln!(
        s,
        "Sent: {} photos, {} motion, {} time-lapse ({} failed, {} skipped)",
        SENT[Kind::Photo.index()].load(Ordering::Relaxed),
        SENT[Kind::Motion.index()].load(Ordering::Relaxed),
        SENT[Kind::Timelapse.index()].load(Ordering::Relaxed),
        FAILED.load(Ordering::Relaxed),
        SKIPPED.load(Ordering::Relaxed)
    );
    let up = Instant::now().as_secs();
    let _ = writeln!(
        s,
        "Wi-Fi: {} dBm | up {} h {} min",
        net::rssi().unwrap_or(0),
        up / 3600,
        up / 60 % 60
    );
    let _ = write!(
        s,
        "Free heap: {} KiB internal, {} KiB PSRAM",
        esp_alloc::HEAP.free_caps(MemoryCapability::Internal.into()) / 1024,
        esp_alloc::HEAP.free_caps(MemoryCapability::External.into()) / 1024
    );
    if let Some(clock) = CLOCK.lock(Cell::get) {
        let _ = write!(s, "\n{}", clock.now());
    }
    s
}

/// Asks NTP for the time until it answers (certificates can't be checked
/// without it) and sets it for the status, the captions and TLS.
async fn sync_clock(stack: Stack<'static>) -> Clock {
    let mut retry = Duration::from_secs(2);
    loop {
        match Clock::sync(stack, NTP_SERVER).await {
            Ok(clock) => {
                CLOCK.lock(|c| c.set(Some(clock)));
                https::set_time(clock.unix());
                return clock;
            }
            Err(e) => {
                warn!(
                    "NTP query to {NTP_SERVER} failed: {e}; retrying in {} s",
                    retry.as_secs()
                );
                Timer::after(retry).await;
                retry = (retry * 2).min(Duration::from_secs(60));
            }
        }
    }
}

/// Checks that certificate dates are enforced: with the clock 30 years
/// ahead, Telegram's certificate has expired and the handshake must fail.
async fn check_expiry_enforced(bot: &mut Bot, unix: u64) {
    const THIRTY_YEARS_S: u64 = 30 * 365 * 86_400;
    https::set_time(unix + THIRTY_YEARS_S);
    let result = bot.call("getMe", "", &[], Duration::from_secs(0)).await;
    https::set_time(unix);
    match result {
        Err(e) if e == "Handshake" => {
            info!("TLS self-test: an expired certificate is rejected, dates are checked");
        }
        Err(e) => warn!("TLS self-test inconclusive: {e}"),
        Ok(_) => warn!("TLS self-test FAILED: an expired certificate was accepted"),
    }
}

/// Waits for the network, syncs the clock, then runs the bot: long-polls
/// for commands and sends the camera's pictures. In low-power mode it switches
/// the radio off in between.
#[allow(
    clippy::large_stack_frames,
    reason = "the TLS session lives in the task's future, which embassy keeps in a static pool"
)]
#[embassy_executor::task]
async fn bot_task(stack: Stack<'static>, mut radio: RadioSwitch, mut bot: Bot) {
    stack.wait_config_up().await;
    net::print_config(stack);
    let clock = sync_clock(stack).await;
    info!("NTP: {}", clock.now());
    let started_unix = clock.unix();
    let mut synced_at = Instant::now();
    check_expiry_enforced(&mut bot, started_unix).await;

    match bot
        .call(
            "setMyCommands",
            "application/json",
            &[COMMANDS_JSON.as_bytes()],
            Duration::from_secs(0),
        )
        .await
    {
        Ok(_) => info!("Bot online, command menu set"),
        Err(e) => warn!("setMyCommands failed: {e}"),
    }
    if let Some(owner) = bot.owner {
        bot.send_text(owner, "Camera online. /help lists the commands.")
            .await;
    }

    let mut offset: i64 = 0;
    loop {
        if synced_at.elapsed() >= CLOCK_RESYNC {
            // Quietly keep the old time if NTP doesn't answer now.
            if let Ok(clock) = Clock::sync(stack, NTP_SERVER).await {
                CLOCK.lock(|c| c.set(Some(clock)));
                https::set_time(clock.unix());
            }
            synced_at = Instant::now();
        }
        if let Ok(picture) = READY.try_receive() {
            bot.send_photo(picture).await;
            continue;
        }
        // Long poll, cut short when the camera has a picture: the updates
        // aren't confirmed yet, so Telegram sends them again next time.
        // In low-power mode it ends when the radio goes off; right after a
        // wake-up it only picks up the commands that are already waiting.
        let poll_s = if LOW_POWER.load(Ordering::Relaxed) {
            let awake = bot.awake_until.saturating_duration_since(Instant::now());
            awake.as_secs().min(POLL_S)
        } else {
            POLL_S
        };
        let method = format!(
            "getUpdates?offset={offset}&timeout={poll_s}&limit=5&allowed_updates=%5B%22message%22%5D"
        );
        let poll = bot.call(&method, "", &[], Duration::from_secs(poll_s));
        let result = select(poll, READY.ready_to_receive()).await;
        let len = match result {
            Either::Second(()) => continue,
            Either::First(Ok(len)) => len,
            Either::First(Err(e)) => {
                warn!("getUpdates failed: {e}");
                if bot.sleep_due() {
                    sleep_until_picture(stack, &mut radio).await;
                    continue;
                }
                Timer::after(Duration::from_secs(5)).await;
                continue;
            }
        };
        let Some(updates) = core::str::from_utf8(&bot.buf[..len])
            .ok()
            .and_then(parse_updates)
        else {
            warn!("getUpdates: unexpected answer");
            Timer::after(Duration::from_secs(5)).await;
            continue;
        };
        // Only when no command is left: there may be more than one answer's worth.
        if updates.is_empty() && bot.sleep_due() {
            sleep_until_picture(stack, &mut radio).await;
            continue;
        }
        for update in updates {
            offset = update.update_id + 1;
            let Some(message) = update.message else {
                continue;
            };
            if message.date + STALE_S < started_unix {
                info!("skipped a message sent before the camera started");
                continue;
            }
            bot.handle(message).await;
        }
    }
}
