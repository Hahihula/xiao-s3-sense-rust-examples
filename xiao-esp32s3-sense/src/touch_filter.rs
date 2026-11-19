//! Touch detection for one capacitive touch pad, independent of the hardware.
//!
//! A touch increases a pad's raw count. [`PadFilter`] smooths the raw counts,
//! tracks a slowly adapting baseline of the untouched pad and detects touches
//! against it with hysteresis. It is fed raw counts; `touch::TouchSensor`
//! reads them from the hardware. Adapted from the ESP-VoCat examples.

/// Detection thresholds, in per mille above the baseline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Thresholds {
    /// A touch starts when the smoothed reading rises this far above the baseline.
    pub touch: u32,
    /// A touch ends when the smoothed reading falls below this.
    pub release: u32,
    /// The baseline only follows rising readings up to this far above it.
    pub drift: u32,
}

impl Thresholds {
    /// Defaults for a finger on a bare XIAO header pin or a short wire: the
    /// count rises far more than this, while a hand nearby raises it a little.
    pub const DEFAULT: Self = Self {
        touch: 100,
        release: 50,
        drift: 10,
    };
}

impl Default for Thresholds {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Filtered state of one pad.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PadFilter {
    /// Latest raw count.
    pub raw: u32,
    /// Raw counts averaged over the last few updates.
    pub smooth: u32,
    /// Slowly adapting value of the untouched pad.
    pub baseline: u32,
    /// Debounced touch state.
    pub touched: bool,
    thresholds: Thresholds,
}

impl PadFilter {
    /// An untouched pad reading `raw`, with the default thresholds.
    #[must_use]
    pub fn new(raw: u32) -> Self {
        Self::with_thresholds(raw, Thresholds::DEFAULT)
    }

    /// An untouched pad reading `raw`.
    #[must_use]
    pub fn with_thresholds(raw: u32, thresholds: Thresholds) -> Self {
        Self {
            raw,
            smooth: raw,
            baseline: raw,
            touched: false,
            thresholds,
        }
    }

    /// How far the smoothed reading is above the baseline, in per mille.
    #[must_use]
    pub fn delta_permille(&self) -> i32 {
        if self.baseline == 0 {
            return 0;
        }
        ((i64::from(self.smooth) - i64::from(self.baseline)) * 1000 / i64::from(self.baseline))
            as i32
    }

    /// Feeds one raw sample into the filter. Returns the new touch state if
    /// it changed.
    pub fn update(&mut self, raw: u32) -> Option<bool> {
        self.raw = raw;
        self.smooth = ((u64::from(self.smooth) * 3 + u64::from(raw)) / 4) as u32;

        let above = u64::from(self.smooth.saturating_sub(self.baseline));
        let baseline = u64::from(self.baseline);
        let was = self.touched;
        let threshold = if self.touched {
            self.thresholds.release
        } else {
            self.thresholds.touch
        };
        self.touched = above * 1000 > baseline * u64::from(threshold);

        // Follow slow drift (temperature, humidity) only while untouched.
        // Falling readings are followed faster, so a baseline taken during a
        // touch recovers. Rising readings are only followed close to the
        // baseline, so a hovering hand doesn't drag the baseline up.
        if !self.touched {
            let diff = i64::from(self.smooth) - i64::from(self.baseline);
            let step = if diff < 0 {
                diff / 8
            } else if above * 1000 <= baseline * u64::from(self.thresholds.drift) {
                diff / 64
            } else {
                0
            };
            self.baseline = (i64::from(self.baseline) + step) as u32;
        }

        (self.touched != was).then_some(self.touched)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(f: &mut PadFilter, raw: u32, n: usize) -> Option<bool> {
        let mut last = None;
        for _ in 0..n {
            if let Some(t) = f.update(raw) {
                last = Some(t);
            }
        }
        last
    }

    #[test]
    fn idle_stays_untouched() {
        let mut f = PadFilter::new(30_000);
        assert_eq!(feed(&mut f, 30_000, 100), None);
        assert!(!f.touched);
        assert_eq!(f.delta_permille(), 0);
    }

    #[test]
    fn touch_and_release() {
        let mut f = PadFilter::new(30_000);
        assert_eq!(feed(&mut f, 45_000, 10), Some(true));
        assert!(f.touched);
        assert!(f.delta_permille() > 400);
        // The baseline doesn't move while touched.
        assert_eq!(f.baseline, 30_000);
        assert_eq!(feed(&mut f, 30_000, 20), Some(false));
        assert!(!f.touched);
    }

    #[test]
    fn small_rise_is_no_touch_and_does_not_drag_baseline() {
        let mut f = PadFilter::new(30_000);
        // +5 % (a hand nearby): below the touch threshold, above drift.
        assert_eq!(feed(&mut f, 31_500, 500), None);
        assert_eq!(f.baseline, 30_000);
    }

    #[test]
    fn slow_drift_is_followed() {
        let mut f = PadFilter::new(30_000);
        let mut raw = 30_000;
        for _ in 0..2000 {
            raw += 1;
            assert_eq!(f.update(raw), None);
        }
        assert!(f.baseline > 31_500, "baseline {}", f.baseline);
    }

    #[test]
    fn falling_baseline_recovers_fast() {
        // Calibrated while touched: the baseline is too high.
        let mut f = PadFilter::new(45_000);
        feed(&mut f, 30_000, 100);
        assert!(f.baseline < 30_500, "baseline {}", f.baseline);
        assert_eq!(feed(&mut f, 45_000, 10), Some(true));
    }

    #[test]
    fn hysteresis() {
        let mut f = PadFilter::new(10_000);
        assert_eq!(feed(&mut f, 11_200, 20), Some(true)); // +12 %
        // +7 %: between release (5 %) and touch (10 %), stays touched.
        assert_eq!(feed(&mut f, 10_700, 20), None);
        assert!(f.touched);
        assert_eq!(feed(&mut f, 10_300, 20), Some(false)); // +3 %
    }
}
