//! Board-level constants and common initialisation for the XIAO ESP32-S3 Sense.
//!
//! ESP32-S3R8 (8 MB octal PSRAM in the package) with 8 MB external flash.
//!
//! | Function                       | GPIO                                      |
//! |--------------------------------|-------------------------------------------|
//! | BOOT button                    | 0 (active low)                            |
//! | D0 / D1 / D2 / D3 (A0-A3)      | 1 / 2 / 3 / 4                             |
//! | D4 / D5 (A4/A5, I2C SDA / SCL) | 5 / 6                                     |
//! | D6 / D7 (UART0 TX / RX)        | 43 / 44                                   |
//! | D8 / D9 / D10 (SPI SCK/MISO/MOSI, A8-A10) | 7 / 8 / 9                      |
//! | USB D- / D+ (USB-Serial-JTAG)  | 19 / 20                                   |
//! | User LED (orange)              | 21 (active low)                           |
//! | Sense: microSD CS              | 21 (shared with the user LED)             |
//! | Sense: microSD SCK / MISO / MOSI | 7 / 8 / 9 (shared with D8-D10)          |
//! | Sense: PDM mic CLK / DATA      | 42 / 41                                   |
//! | Sense: camera XCLK / PCLK      | 10 / 13                                   |
//! | Sense: camera VSYNC / HREF     | 38 / 47                                   |
//! | Sense: camera SIOD / SIOC (SCCB) | 40 / 39                                 |
//! | Sense: camera Y2..Y9 (D0..D7)  | 15 / 17 / 18 / 16 / 14 / 12 / 11 / 48     |
//!
//! The charge LED (red) is driven by the charger, not by a GPIO. The board
//! has no battery voltage divider.

use esp_hal::{
    Blocking,
    clock::CpuClock,
    gpio::{Level, Output, OutputConfig},
    i2c::master::{Config as I2cConfig, ConfigError, I2c, Instance as I2cInstance},
    peripherals::{GPIO5, GPIO6, GPIO21, GPIO39, GPIO40, PSRAM, Peripherals},
    psram::{Psram, PsramConfig, PsramMode, SpiRamFreq},
    time::Rate,
};

/// 7-bit I2C addresses of the devices on the board.
pub mod i2c_addr {
    /// OV3660 camera on the camera bus (SCCB, GPIO40/39). Answers only while
    /// the camera clock (XCLK) runs.
    pub const OV3660: u8 = 0x3C;
}

/// Frequency of the camera master clock (XCLK on GPIO10), as in Seeed's and
/// Espressif's examples for this board.
pub const CAMERA_XCLK: Rate = Rate::from_mhz(20);

/// Creates the I2C master on the header pins D4 (SDA, GPIO5) and D5 (SCL,
/// GPIO6), the Grove I2C of the XIAO expansion boards, at 100 kHz.
///
/// The XIAO has no pull-ups on these pins: the connected module (Grove
/// modules have them) or external resistors must provide them.
pub fn i2c_header<'d>(
    i2c: impl I2cInstance + 'd,
    sda: GPIO5<'d>,
    scl: GPIO6<'d>,
) -> Result<I2c<'d, Blocking>, ConfigError> {
    let config = I2cConfig::default().with_frequency(Rate::from_khz(100));
    Ok(I2c::new(i2c, config)?.with_sda(sda).with_scl(scl))
}

/// Creates the I2C master for the camera's SCCB bus (SDA GPIO40, SCL GPIO39)
/// at 100 kHz. The camera only answers while XCLK runs.
pub fn i2c_camera<'d>(
    i2c: impl I2cInstance + 'd,
    sda: GPIO40<'d>,
    scl: GPIO39<'d>,
) -> Result<I2c<'d, Blocking>, ConfigError> {
    let config = I2cConfig::default().with_frequency(Rate::from_khz(100));
    Ok(I2c::new(i2c, config)?.with_sda(sda).with_scl(scl))
}

/// Initialises the HAL with the maximum CPU clock (240 MHz).
///
/// Logging and the heap are the application's choice:
///
/// ```ignore
/// let p = xiao_esp32s3_sense::board::init();
/// xiao_esp32s3_sense::board::init_logger(); // with the `log` feature
/// // Internal heap in the RAM the bootloader used, then PSRAM if wanted:
/// esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: xiao_esp32s3_sense::board::RECLAIMED_HEAP);
/// xiao_esp32s3_sense::board::psram_heap(p.PSRAM);
/// ```
///
/// The caller still has to start `esp_rtos` with a `TIMG0` timer.
#[must_use]
pub fn init() -> Peripherals {
    esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()))
}

/// Size of the internal RAM the second-stage bootloader used and the
/// application can reclaim as heap (`#[esp_hal::ram(reclaimed)]`), in bytes.
pub const RECLAIMED_HEAP: usize = 73_744;

/// Logs through `esp-println` to the USB-Serial-JTAG console (the USB-C
/// port), at the level in the `ESP_LOG` environment variable at build time.
#[cfg(feature = "log")]
pub fn init_logger() {
    esp_println::logger::init_logger_from_env();
}

/// Initialises the 8 MB octal PSRAM at 80 MHz (the esp-hal default is 40 MHz).
pub fn psram(psram: PSRAM<'static>) -> Psram {
    let config = PsramConfig {
        mode: PsramMode::OctalSpi,
        ram_frequency: SpiRamFreq::Freq80m,
        ..Default::default()
    };
    Psram::new(psram, config)
}

/// Initialises PSRAM with [`psram`] and adds all of it to the heap, after any
/// internal-RAM regions: allocations that don't fit into internal RAM then
/// come from PSRAM. Call at most once. Returns the PSRAM size in bytes.
pub fn psram_heap(psram: PSRAM<'static>) -> usize {
    let psram = self::psram(psram);
    let (_, size) = psram.raw_parts();
    esp_alloc::psram_allocator!(&psram);
    size
}

/// Waits two seconds so a serial monitor started right after reset catches the
/// first log lines. The USB-Serial-JTAG console re-enumerates on every chip
/// reset, and anything printed before the host reconnects is lost.
pub async fn wait_for_console() {
    embassy_time::Timer::after(embassy_time::Duration::from_secs(2)).await;
}

/// The orange user LED (GPIO21, active low).
///
/// GPIO21 is also the chip select of the microSD slot on the Sense board, so
/// a firmware uses either the LED or the SD card.
pub struct UserLed<'d>(Output<'d>);

impl<'d> UserLed<'d> {
    /// Creates the LED driver, initially off.
    pub fn new(pin: GPIO21<'d>) -> Self {
        Self(Output::new(pin, Level::High, OutputConfig::default()))
    }

    /// Turns the LED on or off.
    pub fn set(&mut self, on: bool) {
        self.0.set_level(if on { Level::Low } else { Level::High });
    }

    /// Inverts the LED state.
    pub fn toggle(&mut self) {
        self.0.toggle();
    }
}
