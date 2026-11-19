//! The orange user LED (GPIO21, active low) dimmed with PWM from the LEDC.
//!
//! For plain on/off use [`UserLed`](crate::board::UserLed) instead; this
//! driver takes the LEDC peripheral.
//!
//! GPIO21 is also the chip select of the microSD slot on the Sense board, so
//! a firmware uses either the LED or the SD card.

use esp_hal::{
    gpio::{DriveMode, Level, Output, OutputConfig},
    ledc::{
        LSGlobalClkSource, Ledc, LowSpeed,
        channel::{self, Channel, ChannelHW, ChannelIFace},
        timer::{self, Timer, TimerIFace},
    },
    peripherals::{GPIO21, LEDC},
    time::Rate,
};
use static_cell::StaticCell;

pub use esp_hal::ledc::channel::Error;

/// PWM resolution: 13 bits (0..=8191) at 5 kHz, well above visible flicker.
const DUTY_BITS: u32 = 13;
const DUTY_MAX: u32 = (1 << DUTY_BITS) - 1;
const PWM_FREQ: Rate = Rate::from_khz(5);

/// The user LED on LEDC low-speed timer 0 / channel 0.
pub struct LedPwm {
    channel: Channel<'static, LowSpeed>,
}

impl LedPwm {
    /// Sets up the LEDC and the LED, initially off. Call at most once (the
    /// LEDC timer lives in a static).
    pub fn new(ledc: LEDC<'static>, pin: GPIO21<'static>) -> Result<Self, Error> {
        static LEDC: StaticCell<Ledc<'static>> = StaticCell::new();
        static TIMER: StaticCell<Timer<'static, LowSpeed>> = StaticCell::new();

        let ledc = LEDC.init(Ledc::new(ledc));
        ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);

        let timer = TIMER.init(ledc.timer::<LowSpeed>(timer::Number::Timer0));
        timer
            .configure(timer::config::Config {
                duty: timer::config::Duty::Duty13Bit,
                clock_source: timer::LSClockSource::APBClk,
                frequency: PWM_FREQ,
            })
            .map_err(|_| Error::Timer)?;

        // The LED lights when the pin is low: invert the PWM output in the
        // GPIO matrix, so duty 0 is off and full duty is fully on.
        let pin = Output::new(pin, Level::High, OutputConfig::default())
            .into_peripheral_output()
            .with_output_inverter(true);
        let mut channel = ledc.channel(channel::Number::Channel0, pin);
        channel.configure(channel::config::Config {
            timer,
            duty_pct: 0,
            drive_mode: DriveMode::PushPull,
        })?;
        Ok(Self { channel })
    }

    /// Sets the raw PWM duty, 0 (off) ..= 8191 (fully on). Values above the
    /// maximum are clamped.
    pub fn set_duty(&self, duty: u32) {
        self.channel.set_duty_hw(duty.min(DUTY_MAX));
    }

    /// Sets the perceived brightness, 0 (off) ..= 255 (fully on), with a
    /// gamma of 2 so equal steps look equally bright.
    pub fn set_brightness(&self, level: u8) {
        self.set_duty(gamma(level));
    }

    /// Turns the LED fully on or off.
    pub fn set(&self, on: bool) {
        self.set_duty(if on { DUTY_MAX } else { 0 });
    }
}

/// Maps a perceived brightness 0..=255 to a 13-bit duty (gamma 2).
fn gamma(level: u8) -> u32 {
    let l = u32::from(level);
    // 255^2 = 65025; scale to 0..=8191, rounding to nearest.
    (l * l * DUTY_MAX + 65025 / 2) / 65025
}
