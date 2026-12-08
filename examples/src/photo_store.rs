//! Photos on the microSD card, for the camera demos: saved as
//! `CAM/<kind><number>.JPG` (see [`crate::photos`]), listed and read back.
//!
//! The card must be FAT-formatted. The numbering continues from the
//! highest number on the card, so nothing is overwritten.

use core::ops::ControlFlow;

use xiao_esp32s3_sense::sdcard::{
    MAX_CLOCK, SdCard,
    embedded_sdmmc::{
        BlockDevice, Error as SdmmcError, Mode, RawDirectory, RawVolume, TimeSource, VolumeIdx,
        VolumeManager,
    },
};

use crate::photos::{Counters, Kind, PhotoName};

/// The directory the photos go to.
pub const DIR: &str = "CAM";

/// File system errors.
pub type FsError<'d> = SdmmcError<<SdCard<'d> as BlockDevice>::Error>;

/// Why the store failed.
#[derive(Debug)]
pub enum StoreError<'d> {
    /// The SPI bus couldn't be set up.
    Setup,
    /// No card in the slot (or it doesn't answer).
    NoCard,
    /// A file system error.
    Fs(FsError<'d>),
    /// All 9,999,999 numbers of a kind are used.
    Full,
    /// The photo doesn't fit the buffer.
    TooLarge,
}

impl<'d> From<FsError<'d>> for StoreError<'d> {
    fn from(e: FsError<'d>) -> Self {
        Self::Fs(e)
    }
}

/// The photo directory on the card.
pub struct PhotoStore<'d, T: TimeSource> {
    fs: VolumeManager<SdCard<'d>, T>,
    _volume: RawVolume,
    dir: RawDirectory,
    counters: Counters,
    photos: u32,
}

impl<'d, T: TimeSource> PhotoStore<'d, T> {
    /// Opens the first FAT volume of `card`, creates [`DIR`] if needed and
    /// counts the photos in it. `time` dates the files.
    ///
    /// # Errors
    ///
    /// No card, no FAT volume or a card error.
    pub fn open(card: SdCard<'d>, time: T) -> Result<Self, StoreError<'d>> {
        if card.card_type().is_none() {
            return Err(StoreError::NoCard);
        }
        let _ = card.set_clock(MAX_CLOCK);
        let fs = VolumeManager::new(card, time);
        let volume = fs.open_raw_volume(VolumeIdx(0))?;
        let root = fs.open_root_dir(volume)?;
        let dir = match fs.open_dir(root, DIR) {
            Ok(dir) => dir,
            Err(SdmmcError::NotFound) => {
                fs.make_dir_in_dir(root, DIR)?;
                fs.open_dir(root, DIR)?
            }
            Err(e) => return Err(e.into()),
        };
        fs.close_dir(root)?;

        let mut store = Self {
            fs,
            _volume: volume,
            dir,
            counters: Counters::default(),
            photos: 0,
        };
        let mut counters = Counters::default();
        let mut photos = 0;
        store.list(|name, _size| {
            counters.see(name);
            photos += 1;
        })?;
        store.counters = counters;
        store.photos = photos;
        Ok(store)
    }

    /// Photos on the card.
    #[must_use]
    pub fn photos(&self) -> u32 {
        self.photos
    }

    /// The highest number of `kind` on the card (0 if none).
    #[must_use]
    pub fn last(&self, kind: Kind) -> u32 {
        self.counters.last(kind)
    }

    /// Saves `jpeg` as the next photo of `kind` and returns its name.
    ///
    /// # Errors
    ///
    /// A card error, or [`StoreError::Full`].
    pub fn save(&mut self, kind: Kind, jpeg: &[u8]) -> Result<PhotoName, StoreError<'d>> {
        let name = self.counters.next(kind).ok_or(StoreError::Full)?;
        let short = heapless_name(name);
        let file = self
            .fs
            .open_file_in_dir(self.dir, short.as_str(), Mode::ReadWriteCreate)?;
        let written = self.fs.write(file, jpeg);
        let closed = self.fs.close_file(file);
        written?;
        closed?;
        self.photos += 1;
        Ok(name)
    }

    /// Calls `f` with the name and size of every photo, in directory order
    /// (usually oldest first). Other files are skipped.
    ///
    /// # Errors
    ///
    /// A card error.
    pub fn list(&self, mut f: impl FnMut(PhotoName, u32)) -> Result<(), StoreError<'d>> {
        self.fs.iterate_dir(self.dir, |entry| {
            if !entry.attributes.is_directory()
                && let Some(name) =
                    PhotoName::parse(entry.name.base_name(), entry.name.extension())
            {
                f(name, entry.size);
            }
            ControlFlow::Continue(())
        })?;
        Ok(())
    }

    /// Reads photo `name` into `buf` and returns its length.
    ///
    /// # Errors
    ///
    /// A card error (`NotFound` if there is no such photo), or
    /// [`StoreError::TooLarge`].
    pub fn read(&self, name: PhotoName, buf: &mut [u8]) -> Result<usize, StoreError<'d>> {
        let short = heapless_name(name);
        let file = self
            .fs
            .open_file_in_dir(self.dir, short.as_str(), Mode::ReadOnly)?;
        let result = self.read_open(file, buf);
        let closed = self.fs.close_file(file);
        let len = result?;
        closed?;
        Ok(len)
    }

    fn read_open(
        &self,
        file: xiao_esp32s3_sense::sdcard::embedded_sdmmc::RawFile,
        buf: &mut [u8],
    ) -> Result<usize, StoreError<'d>> {
        let len = self.fs.file_length(file)? as usize;
        let dst = buf.get_mut(..len).ok_or(StoreError::TooLarge)?;
        let mut done = 0;
        while done < len {
            match self.fs.read(file, &mut dst[done..])? {
                0 => break,
                n => done += n,
            }
        }
        Ok(done)
    }

    /// Deletes photo `name`.
    ///
    /// # Errors
    ///
    /// A card error (`NotFound` if there is no such photo).
    pub fn delete(&mut self, name: PhotoName) -> Result<(), StoreError<'d>> {
        let short = heapless_name(name);
        self.fs.delete_entry_in_dir(self.dir, short.as_str())?;
        self.photos = self.photos.saturating_sub(1);
        Ok(())
    }
}

/// `name` as text, without allocating: 12 bytes.
fn heapless_name(name: PhotoName) -> ShortName {
    let mut s = ShortName::default();
    let _ = core::fmt::Write::write_fmt(&mut s, format_args!("{name}"));
    s
}

/// A 12-character string on the stack.
#[derive(Default)]
struct ShortName {
    buf: [u8; 12],
    len: usize,
}

impl ShortName {
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl core::fmt::Write for ShortName {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let dst = self
            .buf
            .get_mut(self.len..self.len + s.len())
            .ok_or(core::fmt::Error)?;
        dst.copy_from_slice(s.as_bytes());
        self.len += s.len();
        Ok(())
    }
}
