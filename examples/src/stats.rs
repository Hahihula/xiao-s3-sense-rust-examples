//! Simple randomness checks for demo 04, independent of the hardware.

/// Byte frequency counts.
pub type Histogram = [u32; 256];

/// Adds the bytes of `data` to `hist` and returns how many one bits they contain.
pub fn accumulate(hist: &mut Histogram, data: &[u8]) -> u64 {
    data.iter()
        .map(|&b| {
            hist[usize::from(b)] += 1;
            u64::from(b.count_ones())
        })
        .sum()
}

/// Pearson's chi-square statistic of a byte histogram against the uniform
/// distribution. With 255 degrees of freedom, values between about 205 and
/// 310 are expected 99 % of the time for good random data.
#[must_use]
pub fn chi_square(hist: &Histogram) -> f32 {
    let total: u64 = hist.iter().map(|&n| u64::from(n)).sum();
    if total == 0 {
        return 0.0;
    }
    let expected = total as f32 / 256.0;
    hist.iter()
        .map(|&n| {
            let d = n as f32 - expected;
            d * d / expected
        })
        .sum()
}

/// Maps a random `u32` to 0..n without modulo bias, or `None` if the value
/// falls into the biased top range and has to be redrawn.
#[must_use]
pub fn uniform_below(r: u32, n: u32) -> Option<u32> {
    assert!(n > 0);
    // Largest multiple of n that fits into the u32 range.
    let zone = u32::MAX - (u32::MAX % n + 1) % n;
    (r <= zone).then_some(r % n)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_bits_and_bytes() {
        let mut hist = [0; 256];
        assert_eq!(accumulate(&mut hist, &[0x00, 0xFF, 0x0F, 0xFF]), 20);
        assert_eq!(hist[0xFF], 2);
        assert_eq!(hist[0x0F], 1);
        assert_eq!(hist[0x00], 1);
    }

    #[test]
    fn chi_square_of_uniform_is_zero() {
        let hist = [100; 256];
        assert_eq!(chi_square(&hist), 0.0);
    }

    #[test]
    fn chi_square_of_constant_is_huge() {
        let mut hist = [0; 256];
        hist[42] = 25_600;
        // 255 bins expected 100, got 0: 255 * 100; one bin 25 500 too many.
        let expected = 255.0 * 100.0 + 25_500.0 * 25_500.0 / 100.0;
        assert!((chi_square(&hist) - expected).abs() < 1.0);
    }

    #[test]
    fn chi_square_of_empty_is_zero() {
        assert_eq!(chi_square(&[0; 256]), 0.0);
    }

    #[test]
    fn uniform_below_rejects_biased_tail() {
        // 2^32 = 4 * 6 * ... : for n = 6, 2^32 % 6 = 4, so the top 4 values are rejected.
        assert_eq!(uniform_below(u32::MAX, 6), None);
        assert_eq!(uniform_below(u32::MAX - 3, 6), None);
        assert_eq!(uniform_below(u32::MAX - 4, 6), Some((u32::MAX - 4) % 6));
        assert_eq!(uniform_below(7, 6), Some(1));
        // Powers of two need no rejection.
        assert_eq!(uniform_below(u32::MAX, 4), Some(3));
        assert_eq!(uniform_below(u32::MAX, 1), Some(0));
    }
}
