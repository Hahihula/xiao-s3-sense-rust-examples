//! Finding JPEG frames in a camera capture buffer, independent of the
//! hardware.
//!
//! A capture can start in the middle of a frame and contain padding after
//! its end, so [`find_frame`] looks for the first complete JPEG: a start of
//! image (`FF D8 FF`) followed by an end of image (`FF D9`). JPEG data never
//! contains `FF D9` elsewhere: an `FF` byte in the compressed data is always
//! followed by `00` (byte stuffing) or a restart marker.

use core::ops::Range;

const SOI: [u8; 3] = [0xFF, 0xD8, 0xFF];
const EOI: [u8; 2] = [0xFF, 0xD9];

/// Returns the byte range of the first complete JPEG image in `data`,
/// including both markers.
#[must_use]
pub fn find_frame(data: &[u8]) -> Option<Range<usize>> {
    let start = find(data, &SOI)?;
    let end = start + SOI.len() + find(&data[start + SOI.len()..], &EOI)? + EOI.len();
    Some(start..end)
}

/// Reads the image width and height from the start-of-frame header
/// (baseline `FF C0` or progressive `FF C2`) of a JPEG image.
#[must_use]
pub fn dimensions(jpeg: &[u8]) -> Option<(u16, u16)> {
    // Walk the marker segments after SOI: FF xx, then a 16-bit length that
    // includes itself.
    let mut i = 2;
    while i + 4 <= jpeg.len() {
        if jpeg[i] != 0xFF {
            return None;
        }
        let marker = jpeg[i + 1];
        let len = usize::from(u16::from_be_bytes([jpeg[i + 2], jpeg[i + 3]]));
        if marker == 0xC0 || marker == 0xC2 {
            // Length (2), precision (1), height (2), width (2).
            let h = jpeg.get(i + 5..i + 7)?;
            let w = jpeg.get(i + 7..i + 9)?;
            return Some((
                u16::from_be_bytes([w[0], w[1]]),
                u16::from_be_bytes([h[0], h[1]]),
            ));
        }
        if marker == 0xDA {
            // Start of scan: the compressed data follows, no SOF found.
            return None;
        }
        i += 2 + len;
    }
    None
}

fn find(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).position(|w| w == needle)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A minimal JPEG header: SOI, an APP0 segment, SOF0 for 640x480, SOS.
    fn header() -> [u8; 31] {
        [
            0xFF, 0xD8, // SOI
            0xFF, 0xE0, 0x00, 0x06, b'J', b'F', b'I', b'F', // APP0, length 6
            0xFF, 0xC0, 0x00, 0x11, 0x08, 0x01, 0xE0, 0x02, 0x80, // SOF0: 480 x 640
            0x03, 0x01, 0x22, 0x00, 0x02, 0x11, 0x01, 0x03, 0x11, 0x01, // components
            0xFF, 0xDA, // SOS
        ]
    }

    #[test]
    fn finds_frame_after_garbage() {
        let mut data = [0u8; 64];
        data[..4].copy_from_slice(&[0x12, 0xFF, 0xD9, 0x00]); // tail of an older frame
        data[10..13].copy_from_slice(&SOI);
        data[20..22].copy_from_slice(&EOI);
        data[30..33].copy_from_slice(&SOI); // the next frame starts
        assert_eq!(find_frame(&data), Some(10..22));
    }

    #[test]
    fn incomplete_frame_is_none() {
        let mut data = [0u8; 32];
        data[4..7].copy_from_slice(&SOI);
        assert_eq!(find_frame(&data), None);
        assert_eq!(find_frame(&[0u8; 8]), None);
        assert_eq!(find_frame(&[]), None);
    }

    #[test]
    fn stuffed_ff_is_not_an_end() {
        let data = [0xFF, 0xD8, 0xFF, 0xE0, 0xFF, 0x00, 0x55, 0xFF, 0xD9, 0x00];
        assert_eq!(find_frame(&data), Some(0..9));
    }

    #[test]
    fn reads_dimensions() {
        assert_eq!(dimensions(&header()), Some((640, 480)));
    }

    #[test]
    fn no_sof_is_none() {
        assert_eq!(dimensions(&[0xFF, 0xD8, 0xFF, 0xDA, 0x00, 0x02]), None);
        assert_eq!(dimensions(&[0xFF, 0xD8, 0x00]), None);
        assert_eq!(dimensions(&header()[..15]), None);
    }
}
