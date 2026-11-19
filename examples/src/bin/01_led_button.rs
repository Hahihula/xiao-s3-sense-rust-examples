//! Demo 01: user LED and BOOT button.
//!
//! The orange user LED (GPIO21) is dimmed with LEDC PWM and plays one of
//! several patterns. A short press of BOOT (GPIO0) switches to the next
//! pattern, a long press (1 s or more) turns the LED off and on again.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embassy_time::{Duration, Timer};
use esp_backtrace as _;
use esp_hal::rng::Rng;
use log::info;
use xiao_esp32s3_sense::{button::BootButton, led::LedPwm};
use xiao_esp32s3_sense_examples::demo::halt;

esp_bootloader_esp_idf::esp_app_desc!();

/// The LED patterns, in the order a short press steps through them.
#[derive(Clone, Copy)]
enum Pattern {
    Blink,
    Breathe,
    Heartbeat,
    Sos,
    Candle,
}

const PATTERNS: [Pattern; 5] = [
    Pattern::Blink,
    Pattern::Breathe,
    Pattern::Heartbeat,
    Pattern::Sos,
    Pattern::Candle,
];

impl Pattern {
    fn name(self) -> &'static str {
        match self {
            Pattern::Blink => "blink (1 Hz)",
            Pattern::Breathe => "breathe",
            Pattern::Heartbeat => "heartbeat",
            Pattern::Sos => "SOS in Morse code",
            Pattern::Candle => "candle flicker",
        }
    }
}

/// A press at least this long toggles the LED off/on instead of switching patterns.
const LONG_PRESS: Duration = Duration::from_secs(1);

/// Index into [`PATTERNS`].
static PATTERN: AtomicU8 = AtomicU8::new(0);
/// Whether the LED is turned off with a long press.
static PAUSED: AtomicBool = AtomicBool::new(false);
/// Raised when the pattern or pause state changes, so the LED task restarts.
static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    xiao_esp32s3_sense_examples::start!(peripherals, "Demo 01: user LED and BOOT button");

    let led = match LedPwm::new(peripherals.LEDC, peripherals.GPIO21) {
        Ok(led) => led,
        Err(e) => halt("LED PWM init failed", e).await,
    };
    spawner.spawn(led_task(led).expect("spawn LED task"));

    let mut button = BootButton::new(peripherals.GPIO0);
    info!(
        "Short press BOOT: next pattern. Hold BOOT for {} s: LED off/on.",
        LONG_PRESS.as_secs()
    );
    info!("Pattern: {}", PATTERNS[0].name());

    loop {
        let held = button.next_press().await;
        if held >= LONG_PRESS {
            let paused = !PAUSED.load(Ordering::Relaxed);
            PAUSED.store(paused, Ordering::Relaxed);
            info!(
                "Long press ({} ms): LED {}",
                held.as_millis(),
                if paused { "off" } else { "on" }
            );
        } else {
            let next = (usize::from(PATTERN.load(Ordering::Relaxed)) + 1) % PATTERNS.len();
            PATTERN.store(next as u8, Ordering::Relaxed);
            PAUSED.store(false, Ordering::Relaxed);
            info!(
                "Short press ({} ms): pattern {}",
                held.as_millis(),
                PATTERNS[next].name()
            );
        }
        CHANGED.signal(());
    }
}

#[embassy_executor::task]
async fn led_task(led: LedPwm) {
    let rng = Rng::new();
    loop {
        if PAUSED.load(Ordering::Relaxed) {
            led.set(false);
            CHANGED.wait().await;
            continue;
        }
        let pattern = PATTERNS[usize::from(PATTERN.load(Ordering::Relaxed))];
        // Each pattern returns `None` as soon as `CHANGED` fires.
        let _ = play(&led, &rng, pattern).await;
    }
}

/// Plays one round of `pattern`. Returns `None` if interrupted by a change.
#[allow(
    clippy::large_stack_frames,
    reason = "the pattern state machine holds a select future per step; it lives in the LED task"
)]
async fn play(led: &LedPwm, rng: &Rng, pattern: Pattern) -> Option<()> {
    match pattern {
        Pattern::Blink => {
            hold(led, 255, 500).await?;
            hold(led, 0, 500).await?;
        }
        Pattern::Breathe => {
            // 1.5 s up, 1.5 s down; the gamma in `set_brightness` makes the
            // linear ramp look smooth.
            for level in (0..=255u8).chain((0..255u8).rev()) {
                hold(led, level, 6).await?;
            }
            hold(led, 0, 300).await?;
        }
        Pattern::Heartbeat => {
            for (level, ms) in [(255, 80), (40, 120), (200, 80), (0, 30)] {
                hold(led, level, ms).await?;
            }
            // Fade out the second beat, then rest.
            for level in (0..40u8).rev() {
                hold(led, level, 10).await?;
            }
            hold(led, 0, 400).await?;
        }
        Pattern::Sos => {
            const DOT: u64 = 150;
            for (i, letter) in [[1u64; 3], [3; 3], [1; 3]].iter().enumerate() {
                for &units in letter {
                    hold(led, 255, units * DOT).await?;
                    hold(led, 0, DOT).await?;
                }
                // Letter gap is 3 units (1 already elapsed).
                if i < 2 {
                    hold(led, 0, 2 * DOT).await?;
                }
            }
            // Word gap is 7 units.
            hold(led, 0, 6 * DOT).await?;
        }
        Pattern::Candle => {
            let r = rng.random();
            let level = 110 + (r % 146) as u8; // 110..=255
            let ms = 30 + u64::from((r >> 8) % 90); // 30..120 ms
            hold(led, level, ms).await?;
        }
    }
    Some(())
}

/// Shows `level` for `ms` milliseconds. Returns `None` if `CHANGED` fired.
async fn hold(led: &LedPwm, level: u8, ms: u64) -> Option<()> {
    led.set_brightness(level);
    match select(Timer::after_millis(ms), CHANGED.wait()).await {
        Either::First(()) => Some(()),
        Either::Second(()) => None,
    }
}
