//! Demo 02: capacitive touch on the header pins.
//!
//! Enables the touch sensor on seven header pins (D0-D5 = GPIO1-6, D8 =
//! GPIO7) through a register-level driver, detects
//! touches against a slowly adapting baseline, logs every touch and release,
//! and prints the readings every two seconds. The user LED is on while any
//! pin is touched. Touch the bare pins with a finger, or solder a short wire
//! or a piece of copper tape to one.
//!
//! D9 and D10 (GPIO8/9) are left out: with the Sense board attached they are
//! the microSD MISO/MOSI lines, whose count is so high that the touch FSM
//! stops scanning all channels.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

extern crate alloc;

use alloc::string::String;
use core::fmt::Write;

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker, Timer};
use esp_backtrace as _;
use log::info;
use xiao_esp32s3_sense::{
    board::UserLed,
    touch::{TouchChannel, TouchSensor},
    touch_filter::{PadFilter, Thresholds},
};

esp_bootloader_esp_idf::esp_app_desc!();

/// Poll period of the touch readings.
const POLL: Duration = Duration::from_millis(20);
/// How often the readings are printed.
const REPORT: Duration = Duration::from_secs(2);
/// Samples averaged for the initial baselines.
const CALIBRATION_SAMPLES: u32 = 8;

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    xiao_esp32s3_sense_examples::start!(peripherals, "Demo 02: capacitive touch");

    let mut led = UserLed::new(peripherals.GPIO21);
    let mut sensor = TouchSensor::new(peripherals.SENS, peripherals.RTC_IO);
    let channels: [TouchChannel<'_>; 7] = [
        sensor.enable(peripherals.GPIO1),
        sensor.enable(peripherals.GPIO2),
        sensor.enable(peripherals.GPIO3),
        sensor.enable(peripherals.GPIO4),
        sensor.enable(peripherals.GPIO5),
        sensor.enable(peripherals.GPIO6),
        sensor.enable(peripherals.GPIO7),
    ];
    sensor.start();

    info!("Calibrating, don't touch the pins...");
    // Let the FSM finish a few scans of all channels.
    Timer::after(Duration::from_millis(50)).await;
    let mut sums = [0u32; 7];
    for _ in 0..CALIBRATION_SAMPLES {
        Timer::after(POLL).await;
        for (sum, ch) in sums.iter_mut().zip(&channels) {
            *sum += sensor.read_raw(ch);
        }
    }
    let mut filters = sums.map(|s| PadFilter::new(s / CALIBRATION_SAMPLES));
    let mut touched_at = [Instant::now(); 7];
    let mut touches = [0u32; 7];

    report(&channels, &filters, "baseline");
    info!(
        "Touch a pin. Touched: rise above {} per mille, released below {} per mille.",
        Thresholds::DEFAULT.touch,
        Thresholds::DEFAULT.release
    );

    let mut ticker = Ticker::every(POLL);
    let mut next_report = Instant::now() + REPORT;
    loop {
        ticker.next().await;

        for (i, ch) in channels.iter().enumerate() {
            let filter = &mut filters[i];
            match filter.update(sensor.read_raw(ch)) {
                Some(true) => {
                    touched_at[i] = Instant::now();
                    touches[i] += 1;
                    info!(
                        "{:>3} (GPIO{}) touched #{}: raw {} baseline {} ({:+} per mille)",
                        ch.label(),
                        ch.channel(),
                        touches[i],
                        filter.raw,
                        filter.baseline,
                        filter.delta_permille()
                    );
                }
                Some(false) => info!(
                    "{:>3} (GPIO{}) released after {} ms",
                    ch.label(),
                    ch.channel(),
                    touched_at[i].elapsed().as_millis()
                ),
                None => {}
            }
        }
        led.set(filters.iter().any(|f| f.touched));

        if Instant::now() >= next_report {
            next_report += REPORT;
            report(&channels, &filters, "raw (per mille)");
        }
    }
}

/// Logs one line with every pin's raw count and its deviation from the
/// baseline in per mille (`*` = touched).
fn report(channels: &[TouchChannel<'_>], filters: &[PadFilter], what: &str) {
    let mut line = String::new();
    for (ch, f) in channels.iter().zip(filters) {
        let _ = write!(
            line,
            " {}={}({:+}){}",
            ch.label(),
            f.raw,
            f.delta_permille(),
            if f.touched { "*" } else { "" }
        );
    }
    info!("{what}:{line}");
}
