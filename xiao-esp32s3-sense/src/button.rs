//! The BOOT button (GPIO0), the board's only user button (the other one is
//! RESET).
//!
//! It is a plain digital input, active low. It is also a strapping pin:
//! holding it during reset enters download mode.

use embassy_time::{Duration, Instant, Timer};
use esp_hal::{
    gpio::{Input, InputConfig, Pull},
    peripherals::GPIO0,
};

/// Contact bounce settling time.
const DEBOUNCE: Duration = Duration::from_millis(20);

/// The BOOT button on GPIO0 (pressed = GND).
pub struct BootButton<'d> {
    input: Input<'d>,
}

impl<'d> BootButton<'d> {
    /// Configures GPIO0 as an input with pull-up.
    pub fn new(gpio0: GPIO0<'d>) -> Self {
        let input = Input::new(gpio0, InputConfig::default().with_pull(Pull::Up));
        Self { input }
    }

    /// Whether the button is held right now (not debounced).
    pub fn is_pressed(&self) -> bool {
        self.input.is_low()
    }

    /// Waits for a debounced press (button down) and returns when it happened.
    pub async fn wait_for_press(&mut self) -> Instant {
        loop {
            self.input.wait_for_low().await;
            Timer::after(DEBOUNCE).await;
            if self.input.is_low() {
                return Instant::now();
            }
        }
    }

    /// Waits for a debounced release (button up).
    pub async fn wait_for_release(&mut self) {
        loop {
            self.input.wait_for_high().await;
            Timer::after(DEBOUNCE).await;
            if self.input.is_high() {
                return;
            }
        }
    }

    /// Waits for a complete debounced press and returns how long it was held.
    pub async fn next_press(&mut self) -> Duration {
        let pressed_at = self.wait_for_press().await;
        self.wait_for_release().await;
        pressed_at.elapsed()
    }
}
