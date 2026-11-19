//! Demo 04: on-chip temperature sensor and true random number generator.
//!
//! Tests the hardware RNG once at start-up. SAR ADC noise is mixed into the
//! RNG (`TrngSource`), which makes its output truly random rather than
//! pseudo-random. The test checks the bit balance and byte distribution
//! (chi-square) of 1 MiB, the throughput, and 60 000 die rolls.
//!
//! Then the entropy source is switched off, because it uses the temperature
//! sensor as its noise input and the sensor reads nonsense while it runs. The
//! demo then logs the chip's internal temperature every second, with
//! min/max/average. The die temperature is above the room temperature and
//! rises with CPU and radio load.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

extern crate alloc;

use alloc::{boxed::Box, vec};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker, Timer};
use esp_backtrace as _;
use esp_hal::rng::{Trng, TrngSource};
use log::info;
use xiao_esp32s3_sense::temperature::{Range, TemperatureSensor};
use xiao_esp32s3_sense_examples::{
    demo::halt,
    stats::{Histogram, accumulate, chi_square, uniform_below},
};

esp_bootloader_esp_idf::esp_app_desc!();

/// Bytes of random data the statistics run over.
const TEST_BYTES: usize = 1024 * 1024;
/// Die rolls for the distribution check.
const ROLLS: u32 = 60_000;
/// Temperature samples averaged per reading (the raw value has ~0.44 °C steps).
const TEMP_SAMPLES: u32 = 16;

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    xiao_esp32s3_sense_examples::start!(
        peripherals,
        "Demo 04: temperature sensor and random number generator"
    );

    // --- Random number generator ---
    // The entropy source routes the temperature sensor into the SAR ADC, so
    // the sensor can't measure while it runs. Dropping it (not
    // `try_disable`, which leaves the hardware as it is) restores the sensor.
    let entropy = TrngSource::new(peripherals.RNG, peripherals.ADC1);
    match Trng::try_new() {
        Ok(trng) => test_rng(&trng),
        Err(e) => halt("TRNG not available", e).await,
    }
    drop(entropy);

    // --- Temperature sensor ---
    let mut tsens = TemperatureSensor::new(peripherals.SENS, Range::Middle);
    info!(
        "Temperature sensor: range -10..80 °C, factory calibration (eFuse) {:+.1} °C",
        tsens.calibration()
    );
    // Let the sensor settle after power-up.
    Timer::after(Duration::from_millis(1)).await;

    info!("Logging the chip temperature every second.");
    let mut min = f32::MAX;
    let mut max = f32::MIN;
    let mut sum = 0.0f32;
    let mut count = 0u32;
    let mut ticker = Ticker::every(Duration::from_secs(1));
    loop {
        ticker.next().await;
        let mut acc = 0.0f32;
        for _ in 0..TEMP_SAMPLES {
            acc += tsens.celsius();
        }
        let t = acc / TEMP_SAMPLES as f32;
        min = min.min(t);
        max = max.max(t);
        sum += t;
        count += 1;
        info!(
            "chip temperature {t:5.1} °C   (min {min:.1}, max {max:.1}, average {:.1} over {count} s)",
            sum / count as f32
        );
    }
}

/// Runs the randomness checks and logs the results.
#[allow(
    clippy::large_stack_frames,
    reason = "the formatting of the long log lines; called once from main"
)]
fn test_rng(trng: &Trng) {
    info!(
        "Random u32: {:08x} {:08x} {:08x} {:08x}",
        trng.random(),
        trng.random(),
        trng.random(),
        trng.random()
    );
    let mut key = [0u8; 16];
    trng.read(&mut key);
    info!("Random 128-bit key: {}", Hex(&key));

    // Bit balance and byte distribution over TEST_BYTES, in 4 KiB chunks.
    // On the heap: the test would otherwise need 5 KiB of stack.
    let mut hist: Box<Histogram> = Box::new([0; 256]);
    let mut ones = 0u64;
    let mut chunk = vec![0u8; 4096];
    let t0 = Instant::now();
    for _ in 0..TEST_BYTES / chunk.len() {
        trng.read(&mut chunk);
        ones += accumulate(&mut hist, &chunk);
    }
    let us = t0.elapsed().as_micros().max(1);
    let bits = TEST_BYTES as u64 * 8;
    info!(
        "{} KiB in {} ms ({} KiB/s, including the statistics)",
        TEST_BYTES / 1024,
        us / 1000,
        TEST_BYTES as u64 * 1_000_000 / 1024 / us
    );
    let ones_permille_x10 = ones * 10_000 / bits;
    info!(
        "Ones: {ones} of {bits} bits = {}.{:02} % (expected 50 % +- 0.02 %)",
        ones_permille_x10 / 100,
        ones_permille_x10 % 100
    );
    let chi = chi_square(&hist);
    info!(
        "Byte chi-square: {chi:.1} (255 degrees of freedom; 205..310 expected 99 % of the time) {}",
        if (180.0..340.0).contains(&chi) {
            "OK"
        } else {
            "SUSPICIOUS"
        }
    );

    // Die rolls, without modulo bias.
    let mut faces = [0u32; 6];
    let mut rejected = 0u32;
    let mut rolls = 0;
    while rolls < ROLLS {
        match uniform_below(trng.random(), 6) {
            Some(face) => {
                faces[face as usize] += 1;
                rolls += 1;
            }
            None => rejected += 1,
        }
    }
    info!(
        "{ROLLS} die rolls: 1:{} 2:{} 3:{} 4:{} 5:{} 6:{} (expected {} each, {rejected} redrawn)",
        faces[0],
        faces[1],
        faces[2],
        faces[3],
        faces[4],
        faces[5],
        ROLLS / 6
    );
}

/// Formats bytes as lowercase hex.
struct Hex<'a>(&'a [u8]);

impl core::fmt::Display for Hex<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.0.iter().try_for_each(|b| write!(f, "{b:02x}"))
    }
}
