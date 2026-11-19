//! The on-chip temperature sensor of the ESP32-S3.
//!
//! esp-hal 1.2's `tsens` driver covers the RISC-V chips, whose sensor sits in
//! APB_SARADC; on the ESP32-S3 it is in the SENS (RTC) block. This is a port
//! of ESP-IDF's `temperature_sensor_ll` for the S3, with the factory
//! calibration from eFuse.
//!
//! It measures the die temperature, which is above the room temperature and
//! rises with CPU and radio load.
//!
//! **Don't measure while esp-hal's `TrngSource` exists.** It routes the
//! sensor into the SAR ADC as a noise source, and the readings drop to a
//! constant around 5 °C. Drop the `TrngSource` (its `try_disable` leaves the
//! hardware as it is) to get correct readings again.

use esp_hal::{efuse, peripherals::SENS};

/// Conversion from ESP-IDF: `°C = ADC * raw - DAC * offset - OFFSET - delta`.
const ADC_FACTOR: f32 = 0.4386;
const DAC_FACTOR: f32 = 27.88;
const OFFSET_FACTOR: f32 = 20.52;

/// Analog I2C (regi2c) block of the SAR ADC, its host ID, and the register
/// with the sensor's range DAC (`I2C_SARADC_TSENS_DAC`, bits 3..0).
const REGI2C_SAR: u8 = 0x69;
const REGI2C_SAR_HOST: u8 = 1;
const REGI2C_TSENS_DAC: u8 = 6;

unsafe extern "C" {
    // ROM functions (linked through esp-rom-sys), as esp-hal uses them.
    fn esp_rom_regi2c_read(block: u8, block_hostid: u8, reg_add: u8) -> u8;
    fn rom_i2c_writeReg(block: u8, block_hostid: u8, reg_add: u8, indata: u8);
}

/// Measuring range of the sensor (ESP-IDF's `temperature_sensor_attributes`
/// for the S3). Narrower ranges around the middle are more accurate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Range {
    /// 50..125 °C, error < 3 °C.
    Hot,
    /// 20..100 °C, error < 2 °C.
    Warm,
    /// -10..80 °C, error < 1 °C.
    Middle,
    /// -30..50 °C, error < 2 °C.
    Cool,
    /// -40..20 °C, error < 3 °C.
    Cold,
}

impl Range {
    /// Value of the range DAC.
    const fn dac(self) -> u8 {
        match self {
            Range::Hot => 5,
            Range::Warm => 7,
            Range::Middle => 15,
            Range::Cool => 11,
            Range::Cold => 10,
        }
    }

    /// Offset in the conversion formula.
    const fn offset(self) -> i8 {
        match self {
            Range::Hot => -2,
            Range::Warm => -1,
            Range::Middle => 0,
            Range::Cool => 1,
            Range::Cold => 2,
        }
    }
}

fn write_range_dac(dac: u8) {
    // SAFETY: read-modify-write of bits 3..0 of an analog register through
    // the ROM, as ESP-IDF's `REGI2C_WRITE_MASK` does.
    unsafe {
        let reg = esp_rom_regi2c_read(REGI2C_SAR, REGI2C_SAR_HOST, REGI2C_TSENS_DAC);
        rom_i2c_writeReg(
            REGI2C_SAR,
            REGI2C_SAR_HOST,
            REGI2C_TSENS_DAC,
            (reg & !0x0F) | (dac & 0x0F),
        );
    }
}

/// The temperature sensor, powered up.
pub struct TemperatureSensor<'d> {
    _sens: SENS<'d>,
    range: Range,
    /// Factory calibration in °C, subtracted from every reading.
    calibration: f32,
}

impl<'d> TemperatureSensor<'d> {
    /// Sets the measuring range, enables the sensor clock and powers the
    /// sensor up. Wait a few hundred microseconds before the first reading.
    ///
    /// Takes `SENS`, which the touch sensor driver also needs: use one or the
    /// other.
    pub fn new(sens: SENS<'d>, range: Range) -> Self {
        write_range_dac(range.dac());
        let regs = SENS::regs();
        regs.sar_peri_clk_gate_conf()
            .modify(|_, w| w.tsens_clk_en().set_bit());
        regs.sar_tsens_ctrl().modify(|_, w| {
            w.sar_tsens_power_up_force().set_bit();
            w.sar_tsens_power_up().set_bit()
        });
        // SAFETY: 1 fits the 2-bit field (force the sensor on, as ESP-IDF does).
        regs.sar_tsens_ctrl2()
            .modify(|_, w| unsafe { w.sar_tsens_xpd_force().bits(1) });

        Self {
            _sens: sens,
            range,
            calibration: calibration(),
        }
    }

    /// The measuring range.
    #[must_use]
    pub fn range(&self) -> Range {
        self.range
    }

    /// Factory calibration in °C that [`celsius`](Self::celsius) subtracts.
    #[must_use]
    pub fn calibration(&self) -> f32 {
        self.calibration
    }

    /// Takes one measurement and returns the raw 8-bit value.
    pub fn read_raw(&mut self) -> u8 {
        let regs = SENS::regs();
        regs.sar_tsens_ctrl()
            .modify(|_, w| w.sar_tsens_dump_out().set_bit());
        while regs
            .sar_tsens_ctrl()
            .read()
            .sar_tsens_ready()
            .bit_is_clear()
        {}
        regs.sar_tsens_ctrl()
            .modify(|_, w| w.sar_tsens_dump_out().clear_bit());
        regs.sar_tsens_ctrl().read().sar_tsens_out().bits()
    }

    /// Takes one measurement and returns the calibrated temperature in °C.
    /// Resolution is ~0.44 °C.
    pub fn celsius(&mut self) -> f32 {
        to_celsius(self.read_raw(), self.range.offset(), self.calibration)
    }
}

/// Converts a raw reading to °C with the given calibration.
fn to_celsius(raw: u8, offset: i8, calibration: f32) -> f32 {
    ADC_FACTOR * f32::from(raw) - DAC_FACTOR * f32::from(offset) - OFFSET_FACTOR - calibration
}

/// Reads the factory calibration from eFuse (`TEMP_CALIB`: 8-bit magnitude in
/// 0.1 °C, bit 8 = negative). Chips without it read 0.
fn calibration() -> f32 {
    let raw = efuse::read_field_le::<u16>(efuse::TEMP_CALIB);
    let magnitude = f32::from(raw & 0xFF) / 10.0;
    if raw & 0x100 != 0 {
        -magnitude
    } else {
        magnitude
    }
}
