//! Demo 08: PDM microphone level meter.
//!
//! Records the Sense board's PDM microphone (clock GPIO42, data GPIO41) at
//! 16 kHz through I2S0's hardware PDM-to-PCM filter, removes the DC offset
//! and prints a sound level meter four times per second: RMS and peak in
//! dBFS with a bar. A clap (a short peak far above the background) is
//! reported and flashes the user LED. Every 5 seconds the demo also prints
//! the measured sample rate, which checks the clock setup.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant};
use esp_backtrace as _;
use esp_hal::time::Rate;
use log::{info, warn};
use xiao_esp32s3_sense::{board::UserLed, microphone::Microphone};
use xiao_esp32s3_sense_examples::{
    demo::halt,
    level::{DcBlocker, LevelMeter, bar},
};

esp_bootloader_esp_idf::esp_app_desc!();

const SAMPLE_RATE: u32 = 16_000;
/// Length of one meter reading.
const BLOCK: Duration = Duration::from_millis(250);
/// How often the measured sample rate is printed.
const RATE_REPORT: Duration = Duration::from_secs(5);
/// Lower end of the bar.
const BAR_MIN_DBFS: f32 = -80.0;
/// A clap: a peak at least this loud...
const CLAP_PEAK_DBFS: f32 = -20.0;
/// ...and this far above the background level.
const CLAP_ABOVE_BACKGROUND_DB: f32 = 25.0;
/// Readings skipped at start-up while the DC filter settles.
const SETTLE_BLOCKS: u32 = 2;

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    xiao_esp32s3_sense_examples::start!(p, "Demo 08: PDM microphone level meter");

    let mut led = UserLed::new(p.GPIO21);
    let mut mic = match Microphone::new(
        p.I2S0,
        p.DMA_CH0,
        p.GPIO42,
        p.GPIO41,
        Rate::from_hz(SAMPLE_RATE),
    ) {
        Ok(mic) => mic,
        Err(e) => halt("microphone init failed", e).await,
    };
    info!("Recording at {SAMPLE_RATE} Hz. Speak, whistle or clap.");

    let mut dc = DcBlocker::new();
    let mut meter = LevelMeter::new();
    // Slowly following background level, for the clap detection.
    let mut background = -60.0f32;
    let mut blocks = 0u32;
    let mut led_off_at: Option<Instant> = None;

    let mut block_end = Instant::now() + BLOCK;
    let rate_start = Instant::now();
    let mut next_rate_report = rate_start + RATE_REPORT;
    let mut total_samples = 0u64;

    loop {
        match mic
            .read(|s| {
                meter.push(dc.filter(s));
            })
            .await
        {
            Ok(n) => total_samples += n as u64,
            Err(e) => warn!("microphone: {e:?} (stream restarted)"),
        }

        let now = Instant::now();
        if led_off_at.is_some_and(|t| now >= t) {
            led.set(false);
            led_off_at = None;
        }
        if now < block_end {
            continue;
        }
        block_end += BLOCK;
        let level = meter.take();
        blocks += 1;
        if blocks <= SETTLE_BLOCKS {
            continue;
        }

        let mut buf = [0u8; 40];
        let clap = level.peak_dbfs > CLAP_PEAK_DBFS
            && level.peak_dbfs - background > CLAP_ABOVE_BACKGROUND_DB;
        info!(
            "RMS {:6.1} dBFS  peak {:6.1} dBFS |{}|{}",
            level.rms_dbfs,
            level.peak_dbfs,
            bar(&mut buf, level.rms_dbfs, BAR_MIN_DBFS),
            if clap { "  CLAP!" } else { "" }
        );
        if clap {
            led.set(true);
            led_off_at = Some(now + Duration::from_millis(300));
        }
        // The background follows quiet readings quickly and loud ones slowly.
        let k = if level.rms_dbfs < background {
            0.3
        } else {
            0.02
        };
        background += (level.rms_dbfs - background) * k;

        if now >= next_rate_report {
            next_rate_report += RATE_REPORT;
            let us = rate_start.elapsed().as_micros().max(1);
            info!(
                "measured sample rate: {} Hz (configured {SAMPLE_RATE} Hz), background {background:.1} dBFS",
                total_samples * 1_000_000 / us
            );
        }
    }
}
