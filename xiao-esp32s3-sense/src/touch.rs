//! The capacitive touch sensor on the header pins.
//!
//! On the ESP32-S3 the touch channel number equals the GPIO number. The XIAO
//! headers carry touch channels 1-9: D0-D5 (GPIO1-6) and D8-D10 (GPIO7-9).
//! D8-D10 are also the SPI bus of the microSD slot on the Sense board.
//!
//! **With the Sense board attached, don't enable D9 or D10** (GPIO8/9, the
//! microSD MISO/MOSI lines): their raw count goes up to 0.25-3.6 million
//! (other pins read ~20 000), and the touch FSM then stops scanning, so the
//! readings of *all* channels freeze.
//!
//! esp-hal has no touch sensor driver for the ESP32-S3, so [`TouchSensor`]
//! programs the touch FSM directly, following ESP-IDF's `touch_ll` for the
//! S3: the FSM runs in timer mode and scans the enabled channels
//! continuously, and the CPU only reads the raw counts. Touch detection on
//! top of the counts is in [`crate::touch_filter`].

use core::marker::PhantomData;

use esp_hal::peripherals::{
    GPIO1, GPIO2, GPIO3, GPIO4, GPIO5, GPIO6, GPIO7, GPIO8, GPIO9, RTC_CNTL, RTC_IO, SENS,
};

/// Charge/discharge time per channel and scan, in 8 MHz cycles (ESP-IDF default).
const MEAS_CYCLES: u16 = 500;
/// Pause between scans, in RTC slow clock cycles (ESP-IDF default).
const SLEEP_CYCLES: u16 = 0xF;
/// Charge current, 0..=7 (ESP-IDF default slope).
const DAC_SLOPE: u32 = 7;

/// A GPIO that is also a touch channel on the XIAO headers.
pub trait TouchPin {
    /// Touch channel number (equal to the GPIO number).
    const CHANNEL: u8;
    /// Header label, e.g. `"D0"`.
    const LABEL: &'static str;
}

macro_rules! touch_pins {
    ($($gpio:ident = $ch:literal, $label:literal;)*) => {
        $(impl TouchPin for $gpio<'_> {
            const CHANNEL: u8 = $ch;
            const LABEL: &'static str = $label;
        })*
    };
}

touch_pins! {
    GPIO1 = 1, "D0";
    GPIO2 = 2, "D1";
    GPIO3 = 3, "D2";
    GPIO4 = 4, "D3";
    GPIO5 = 5, "D4";
    GPIO6 = 6, "D5";
    GPIO7 = 7, "D8";
    GPIO8 = 8, "D9";
    GPIO9 = 9, "D10";
}

/// A touch channel enabled with [`TouchSensor::enable`]. Holds on to its
/// pin for `'d`.
#[derive(Debug, Clone, Copy)]
pub struct TouchChannel<'d> {
    channel: u8,
    label: &'static str,
    _pin: PhantomData<&'d mut ()>,
}

impl TouchChannel<'_> {
    /// Touch channel number (equal to the GPIO number).
    #[must_use]
    pub const fn channel(&self) -> u8 {
        self.channel
    }

    /// Header label, e.g. `"D0"`.
    #[must_use]
    pub const fn label(&self) -> &'static str {
        self.label
    }
}

/// The touch sensor hardware, scanning all enabled channels continuously.
pub struct TouchSensor<'d> {
    _sens: SENS<'d>,
    _rtc_io: RTC_IO<'d>,
}

impl<'d> TouchSensor<'d> {
    /// Configures the touch FSM, stopped and with no channels enabled.
    /// Enable channels with [`enable`](Self::enable), then call
    /// [`start`](Self::start).
    pub fn new(sens: SENS<'d>, rtc_io: RTC_IO<'d>) -> Self {
        let sens_regs = SENS::regs();
        let rtc = RTC_CNTL::regs();

        // RTC IO registers are only writable with their clock enabled.
        sens_regs
            .sar_peri_clk_gate_conf()
            .modify(|_, w| w.iomux_clk_en().set_bit());

        stop_fsm();

        // SAFETY (all `bits` calls below): the values fit their fields.
        rtc.touch_ctrl1().write(|w| unsafe {
            w.touch_meas_num().bits(MEAS_CYCLES);
            w.touch_sleep_cycles().bits(SLEEP_CYCLES)
        });
        rtc.touch_ctrl2().modify(|_, w| unsafe {
            // Charge between 0.5 V and 2.7 V.
            w.touch_drefh().bits(3);
            w.touch_drefl().bits(0);
            w.touch_drange().bits(3);
            w.touch_xpd_wait().bits(0xFF);
            w.touch_clkgate_en().set_bit()
        });
        rtc.touch_scan_ctrl().modify(|_, w| {
            // Inactive pads are grounded, no denoise channel, no shield pad.
            w.touch_inactive_connection().set_bit();
            w.touch_denoise_en().clear_bit();
            w.touch_shield_pad_en().clear_bit()
        });
        // Read raw data, not the hardware baseline or smoothed value.
        // SAFETY: 0 fits the field.
        sens_regs
            .sar_touch_conf()
            .modify(|_, w| unsafe { w.sar_touch_data_sel().bits(0) });

        Self {
            _sens: sens,
            _rtc_io: rtc_io,
        }
    }

    /// Routes `pin` to the touch sensor and adds it to the scan. Call before
    /// [`start`](Self::start): the FSM stops scanning if channels are added
    /// while it runs.
    pub fn enable<P: TouchPin + 'd>(&mut self, _pin: P) -> TouchChannel<'d> {
        let ch = P::CHANNEL;
        let rtc = RTC_CNTL::regs();

        // Route the pad to the RTC domain, no pulls, no digital input.
        // SAFETY (all `bits` calls below): the values fit their fields.
        RTC_IO::regs()
            .touch_pad(usize::from(ch))
            .modify(|_, w| unsafe {
                w.mux_sel().set_bit();
                w.fun_sel().bits(0);
                w.fun_ie().clear_bit();
                w.slp_sel().clear_bit();
                w.slp_ie().clear_bit();
                w.slp_oe().clear_bit();
                w.rue().clear_bit();
                w.rde().clear_bit();
                w.tie_opt().clear_bit()
            });
        // Channels 0..=9 have 3-bit charge-current fields in TOUCH_DAC,
        // channel 0 at the top (bits 29..=31), channel 9 at bits 2..=4.
        let shift = 29 - 3 * u32::from(ch);
        rtc.touch_dac()
            .modify(|r, w| unsafe { w.bits((r.bits() & !(7 << shift)) | (DAC_SLOPE << shift)) });
        let mask = 1u16 << ch;
        rtc.touch_scan_ctrl().modify(|r, w| unsafe {
            w.touch_scan_pad_map()
                .bits(r.touch_scan_pad_map().bits() | mask)
        });
        SENS::regs()
            .sar_touch_conf()
            .modify(|r, w| unsafe { w.sar_touch_outen().bits(r.sar_touch_outen().bits() | mask) });

        TouchChannel {
            channel: ch,
            label: P::LABEL,
            _pin: PhantomData,
        }
    }

    /// Starts scanning the enabled channels continuously. The first valid
    /// readings are available a few milliseconds later.
    pub fn start(&mut self) {
        start_fsm();
    }

    /// Returns the latest raw count of a channel. Higher means more capacitance.
    #[must_use]
    pub fn read_raw(&self, channel: &TouchChannel<'_>) -> u32 {
        // `sar_touch_status(0)` is channel 1; channel 0 has no status register.
        SENS::regs()
            .sar_touch_status(usize::from(channel.channel) - 1)
            .read()
            .data()
            .bits()
    }
}

/// Stops the FSM and selects timer mode (`touch_ll_set_fsm_mode`).
fn stop_fsm() {
    RTC_CNTL::regs().touch_ctrl2().modify(|_, w| {
        w.touch_start_fsm_en().set_bit();
        w.touch_start_en().clear_bit();
        w.touch_start_force().clear_bit();
        w.touch_slp_timer_en().clear_bit()
    });
    force_timer_done();
}

/// Starts the FSM in timer mode (`touch_ll_start_fsm`).
fn start_fsm() {
    force_timer_done();
    RTC_CNTL::regs()
        .touch_ctrl2()
        .modify(|_, w| w.touch_slp_timer_en().set_bit());
}

fn force_timer_done() {
    let rtc = RTC_CNTL::regs();
    // SAFETY: 3 = force done, 0 = normal; both fit the 2-bit field.
    rtc.touch_ctrl2()
        .modify(|_, w| unsafe { w.touch_timer_force_done().bits(3) });
    rtc.touch_ctrl2()
        .modify(|_, w| unsafe { w.touch_timer_force_done().bits(0) });
}
