//! Sound level metering for the microphone demos, independent of the hardware.
//!
//! [`DcBlocker`] removes the DC offset the PDM microphone path leaves in the
//! samples, [`LevelMeter`] collects RMS and peak over a block of samples and
//! reports them in dBFS (decibels relative to full scale: 0 dBFS is the
//! loudest a 16-bit sample can be, silence is far below).

use libm::log10f;

/// Level reported for a block of digital silence.
pub const FLOOR_DBFS: f32 = -96.0;

/// One-pole high-pass filter (`y = x - x[-1] + a * y[-1]`) that removes the
/// DC offset. The corner is at about 20 Hz for 16 kHz audio.
#[derive(Debug, Clone, Copy, Default)]
pub struct DcBlocker {
    prev_in: i32,
    /// Previous output, in 1/256 sample units for precision.
    prev_out: i32,
}

impl DcBlocker {
    /// Filter coefficient `a` in 1/1024: 1016/1024 ≈ 0.992.
    const A: i32 = 1016;

    /// A filter at rest.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            prev_in: 0,
            prev_out: 0,
        }
    }

    /// Filters one sample.
    pub fn filter(&mut self, x: i16) -> i16 {
        let x = i32::from(x);
        let y = ((x - self.prev_in) << 8) + self.prev_out * Self::A / 1024;
        self.prev_in = x;
        self.prev_out = y;
        (y >> 8).clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16
    }
}

/// RMS and peak of a block of samples, in dBFS.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Level {
    /// Root mean square: the loudness.
    pub rms_dbfs: f32,
    /// Largest absolute sample: the loudest moment.
    pub peak_dbfs: f32,
    /// Samples in the block.
    pub samples: u32,
}

/// Accumulates samples until [`take`](Self::take) reports their level.
#[derive(Debug, Clone, Copy, Default)]
pub struct LevelMeter {
    sum_sq: u64,
    peak: u16,
    samples: u32,
}

impl LevelMeter {
    /// An empty meter.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            sum_sq: 0,
            peak: 0,
            samples: 0,
        }
    }

    /// Adds one sample.
    pub fn push(&mut self, s: i16) {
        let a = s.unsigned_abs();
        self.sum_sq += u64::from(a) * u64::from(a);
        self.peak = self.peak.max(a);
        self.samples += 1;
    }

    /// Returns the level of the samples since the last call and starts over.
    pub fn take(&mut self) -> Level {
        let level = if self.samples == 0 {
            Level {
                rms_dbfs: FLOOR_DBFS,
                peak_dbfs: FLOOR_DBFS,
                samples: 0,
            }
        } else {
            let mean_sq = self.sum_sq as f32 / self.samples as f32;
            Level {
                rms_dbfs: dbfs(libm::sqrtf(mean_sq)),
                peak_dbfs: dbfs(f32::from(self.peak)),
                samples: self.samples,
            }
        };
        *self = Self::new();
        level
    }
}

/// Converts a sample amplitude to dBFS (full scale = 32768).
#[must_use]
pub fn dbfs(amplitude: f32) -> f32 {
    if amplitude <= 0.0 {
        return FLOOR_DBFS;
    }
    (20.0 * log10f(amplitude / 32768.0)).max(FLOOR_DBFS)
}

/// Writes a bar of `width` characters for a level between `min_dbfs` (empty)
/// and 0 dBFS (full) into `buf` and returns it as text.
pub fn bar(buf: &mut [u8], level_dbfs: f32, min_dbfs: f32) -> &str {
    let frac = ((level_dbfs - min_dbfs) / -min_dbfs).clamp(0.0, 1.0);
    let filled = libm::roundf(frac * buf.len() as f32) as usize;
    for (i, c) in buf.iter_mut().enumerate() {
        *c = if i < filled { b'#' } else { b'.' };
    }
    // Only ASCII was written.
    core::str::from_utf8(buf).unwrap_or("")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 0.1
    }

    #[test]
    fn dbfs_values() {
        assert!(close(dbfs(32768.0), 0.0));
        assert!(close(dbfs(16384.0), -6.02));
        assert!(close(dbfs(3276.8), -20.0));
        assert_eq!(dbfs(0.0), FLOOR_DBFS);
        assert_eq!(dbfs(0.0001), FLOOR_DBFS);
    }

    #[test]
    fn meter_square_wave() {
        let mut m = LevelMeter::new();
        for i in 0..1000 {
            m.push(if i % 2 == 0 { 16384 } else { -16384 });
        }
        let l = m.take();
        assert_eq!(l.samples, 1000);
        assert!(close(l.rms_dbfs, -6.02));
        assert!(close(l.peak_dbfs, -6.02));
        // The meter starts over.
        assert_eq!(m.take().samples, 0);
    }

    #[test]
    fn meter_peak_above_rms() {
        let mut m = LevelMeter::new();
        for _ in 0..999 {
            m.push(100);
        }
        m.push(i16::MIN);
        let l = m.take();
        assert!(close(l.peak_dbfs, 0.0));
        assert!(l.rms_dbfs < -25.0);
    }

    #[test]
    fn empty_meter_is_floor() {
        let l = LevelMeter::new().take();
        assert_eq!(l.rms_dbfs, FLOOR_DBFS);
        assert_eq!(l.samples, 0);
    }

    #[test]
    fn dc_blocker_removes_offset() {
        let mut f = DcBlocker::new();
        let mut last = 0;
        for _ in 0..5000 {
            last = f.filter(2000);
        }
        assert!(last.abs() < 5, "residual {last}");
    }

    #[test]
    fn dc_blocker_passes_audio() {
        // A 1 kHz square wave at 16 kHz (8 samples per half period) on top of
        // an offset keeps most of its amplitude.
        let mut f = DcBlocker::new();
        let mut m = LevelMeter::new();
        for i in 0..16_000 {
            let s = if (i / 8) % 2 == 0 { 3000 } else { -1000 };
            let y = f.filter(s);
            if i > 8000 {
                m.push(y);
            }
        }
        // Amplitude ±2000 around the 1000 offset: about -24.3 dBFS.
        let l = m.take();
        assert!((l.rms_dbfs - -24.3).abs() < 1.0, "rms {}", l.rms_dbfs);
    }

    #[test]
    fn bars() {
        let mut buf = [0u8; 10];
        assert_eq!(bar(&mut buf, 0.0, -60.0), "##########");
        assert_eq!(bar(&mut buf, -30.0, -60.0), "#####.....");
        assert_eq!(bar(&mut buf, -90.0, -60.0), "..........");
    }
}
