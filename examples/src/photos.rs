//! Names of the photos the camera demos store on the SD card, independent
//! of the hardware.
//!
//! FAT short names (8.3) without long-name support: one letter for the kind
//! and a 7-digit number, e.g. `M0000042.JPG` for the 42nd motion picture.

use core::fmt;

/// Why a photo was taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    /// A time-lapse frame (`T...`).
    Timelapse,
    /// Motion was detected (`M...`).
    Motion,
    /// Taken on request: BOOT button, web page or chat (`P...`).
    Photo,
}

impl Kind {
    /// All kinds.
    pub const ALL: [Kind; 3] = [Kind::Timelapse, Kind::Motion, Kind::Photo];

    /// The first letter of the file name.
    #[must_use]
    pub const fn letter(self) -> u8 {
        match self {
            Kind::Timelapse => b'T',
            Kind::Motion => b'M',
            Kind::Photo => b'P',
        }
    }

    /// Lower-case name for logs and JSON.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Kind::Timelapse => "timelapse",
            Kind::Motion => "motion",
            Kind::Photo => "photo",
        }
    }

    /// Position in [`Kind::ALL`].
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Kind::Timelapse => 0,
            Kind::Motion => 1,
            Kind::Photo => 2,
        }
    }

    fn from_letter(letter: u8) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|k| k.letter() == letter.to_ascii_uppercase())
    }
}

/// The largest photo number (7 digits).
pub const MAX_NUMBER: u32 = 9_999_999;

/// A photo's name: kind and number.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct PhotoName {
    // Ordered by number, then kind. Private: see [`PhotoName::new`].
    number: u32,
    kind: Kind,
}

impl PhotoName {
    /// The name for photo `number` of `kind`. `None` above [`MAX_NUMBER`].
    #[must_use]
    pub fn new(kind: Kind, number: u32) -> Option<Self> {
        (number <= MAX_NUMBER).then_some(Self { number, kind })
    }

    /// Parses a short name: base name (`M0000042`) and extension (`JPG`), as
    /// stored in a FAT directory entry, case-insensitive.
    #[must_use]
    pub fn parse(base: &[u8], extension: &[u8]) -> Option<Self> {
        if !extension.eq_ignore_ascii_case(b"JPG") || base.len() != 8 {
            return None;
        }
        let kind = Kind::from_letter(base[0])?;
        let digits = &base[1..];
        if !digits.iter().all(u8::is_ascii_digit) {
            return None;
        }
        let number = digits
            .iter()
            .fold(0u32, |n, &d| n * 10 + u32::from(d - b'0'));
        Self::new(kind, number)
    }

    /// Parses a full name such as `M0000042.JPG`.
    #[must_use]
    pub fn parse_str(name: &str) -> Option<Self> {
        let (base, ext) = name.split_once('.')?;
        Self::parse(base.as_bytes(), ext.as_bytes())
    }

    /// The kind.
    #[must_use]
    pub fn kind(&self) -> Kind {
        self.kind
    }

    /// The number.
    #[must_use]
    pub fn number(&self) -> u32 {
        self.number
    }
}

impl fmt::Display for PhotoName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}{:07}.JPG",
            char::from(self.kind.letter()),
            self.number
        )
    }
}

/// The highest number seen per kind, to continue numbering after a restart.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Counters {
    last: [u32; 3],
}

impl Counters {
    /// Remembers `name` if it is the highest of its kind so far.
    pub fn see(&mut self, name: PhotoName) {
        let last = &mut self.last[name.kind().index()];
        *last = (*last).max(name.number());
    }

    /// The highest number seen of `kind` (0 if none).
    #[must_use]
    pub fn last(&self, kind: Kind) -> u32 {
        self.last[kind.index()]
    }

    /// The name for the next photo of `kind`, counting it. `None` when the
    /// numbers are used up.
    pub fn next(&mut self, kind: Kind) -> Option<PhotoName> {
        let n = self.last[kind.index()].checked_add(1)?;
        let name = PhotoName::new(kind, n)?;
        self.last[kind.index()] = n;
        Some(name)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::string::ToString;

    use super::*;

    #[test]
    fn formats_and_parses() {
        let name = PhotoName::new(Kind::Motion, 42).unwrap();
        assert_eq!(name.to_string(), "M0000042.JPG");
        assert_eq!(PhotoName::parse(b"M0000042", b"JPG"), Some(name));
        assert_eq!(PhotoName::parse(b"m0000042", b"jpg"), Some(name));
        assert_eq!(PhotoName::parse_str("M0000042.JPG"), Some(name));
        assert_eq!(name.kind(), Kind::Motion);
        assert_eq!(name.number(), 42);
        assert_eq!(
            PhotoName::new(Kind::Timelapse, MAX_NUMBER)
                .unwrap()
                .to_string(),
            "T9999999.JPG"
        );
    }

    #[test]
    fn rejects_other_files() {
        assert_eq!(PhotoName::parse(b"SNAP0001", b"JPG"), None);
        assert_eq!(PhotoName::parse(b"M0000042", b"TXT"), None);
        assert_eq!(PhotoName::parse(b"M00042", b"JPG"), None);
        assert_eq!(PhotoName::parse(b"X0000042", b"JPG"), None);
        assert_eq!(PhotoName::parse(b"M00a0042", b"JPG"), None);
        assert_eq!(PhotoName::parse_str("../etc"), None);
        assert_eq!(PhotoName::new(Kind::Photo, MAX_NUMBER + 1), None);
    }

    #[test]
    fn counters_continue_numbering() {
        let mut c = Counters::default();
        assert_eq!(c.next(Kind::Photo).unwrap().to_string(), "P0000001.JPG");
        c.see(PhotoName::parse_str("M0000007.JPG").unwrap());
        c.see(PhotoName::parse_str("M0000003.JPG").unwrap());
        assert_eq!(c.last(Kind::Motion), 7);
        assert_eq!(c.next(Kind::Motion).unwrap().to_string(), "M0000008.JPG");
        assert_eq!(c.last(Kind::Timelapse), 0);

        let mut full = Counters::default();
        full.see(PhotoName::new(Kind::Timelapse, MAX_NUMBER).unwrap());
        assert_eq!(full.next(Kind::Timelapse), None);
    }
}
