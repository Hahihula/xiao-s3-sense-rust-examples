//! The microSD slot on the Sense board, in SPI mode.
//!
//! Wiring: SCK GPIO7 (D8), MISO GPIO8 (D9), MOSI GPIO9 (D10), CS GPIO21.
//! **CS is the user LED's pin**, so a firmware uses either the LED or the
//! card, and D8-D10 aren't free while the card is in use.
//!
//! [`SdCard::new`] sets up SPI2, sends the clocks the card needs before its
//! first command and wraps `embedded-sdmmc`'s SPI card driver. [`SdCard`]
//! implements `embedded_sdmmc::BlockDevice`: hand it to an
//! `embedded_sdmmc::VolumeManager` for FAT16/FAT32 files. The card is
//! identified at 400 kHz; [`SdCard::set_clock`] raises the clock afterwards.
//!
//! The wrapper reads the card's CSD register (capacity) itself. Some cards
//! leave the register's CRC7 field at 0, and `embedded-sdmmc` rejects those
//! (`RegisterReadError`) even though every other access works.

use core::cell::Cell;

use embedded_hal::spi::{Operation, SpiDevice};
use embedded_hal_bus::spi::ExclusiveDevice;
/// The FAT file system crate [`SdCard`] plugs into, re-exported so you use
/// the same version.
pub use embedded_sdmmc;
use embedded_sdmmc::{
    Block, BlockCount, BlockDevice, BlockIdx, SdCardError,
    embedded_sdmmc_types::sdcard::{CardType, CmdId, csd::Csd},
};
use esp_hal::{
    Blocking,
    delay::Delay,
    gpio::{Level, Output, OutputConfig},
    peripherals::{GPIO7, GPIO8, GPIO9, GPIO21, SPI2},
    spi::{
        Mode,
        master::{Config, ConfigError, Spi},
    },
    time::Rate,
};

/// SPI clock while the card is identified (the SD spec's maximum for it).
const INIT_CLOCK: Rate = Rate::from_khz(400);
/// The highest clock SD cards support in SPI mode.
pub const MAX_CLOCK: Rate = Rate::from_mhz(25);

/// CMD9 (SEND_CSD) with argument 0 and its CRC7.
const CMD9: [u8; 6] = [0x40 | 9, 0, 0, 0, 0, 0xAF];
/// CMD0 (GO_IDLE_STATE) with its CRC7.
const CMD0: [u8; 6] = [0x40, 0, 0, 0, 0, 0x95];
/// The answer to CMD0: idle, no errors.
const R1_IDLE: u8 = 0x01;
/// How often [`SdCard`] asks for a card before it reports that there is none.
const PROBE_ATTEMPTS: usize = 5;
/// Start token of a data block.
const DATA_START: u8 = 0xFE;

/// The SPI device the card sits on: SPI2 with GPIO21 as chip select.
pub type SdSpi<'d> = ExclusiveDevice<Spi<'d, Blocking>, Output<'d>, Delay>;
type Inner<'d> = embedded_sdmmc::SdCard<SdSpi<'d>, Delay>;

/// Errors from setting up the SPI bus.
#[derive(Debug)]
pub enum SetupError {
    /// The SPI configuration was rejected.
    Config(ConfigError),
    /// Sending the start-up clocks failed.
    Spi(esp_hal::spi::Error),
}

/// The card's CSD register: capacity and whether its checksum is valid.
#[derive(Debug, Clone, Copy)]
pub struct CardInfo {
    /// Usable size in bytes.
    pub capacity_bytes: u64,
    /// Whether the register's CRC7 is correct (some cards leave it at 0).
    pub csd_crc_ok: bool,
}

/// The microSD card.
pub struct SdCard<'d> {
    inner: Inner<'d>,
    /// The card was identified and not [`reset`](SdCard::reset) since.
    ready: Cell<bool>,
}

impl<'d> SdCard<'d> {
    /// Sets up SPI2 for the card. The card itself is initialised on first
    /// use (for example by [`card_type`](Self::card_type)).
    ///
    /// # Errors
    ///
    /// If the SPI configuration is rejected or the start-up clocks can't be
    /// sent.
    pub fn new(
        spi: SPI2<'d>,
        sck: GPIO7<'d>,
        miso: GPIO8<'d>,
        mosi: GPIO9<'d>,
        cs: GPIO21<'d>,
    ) -> Result<Self, SetupError> {
        let mut bus = Spi::new(spi, spi_config(INIT_CLOCK))
            .map_err(SetupError::Config)?
            .with_sck(sck)
            .with_miso(miso)
            .with_mosi(mosi);
        let cs = Output::new(cs, Level::High, OutputConfig::default());

        // The card needs at least 74 clock cycles with CS high before its
        // first command: 10 bytes of 0xFF are 80.
        bus.write(&[0xFF; 10]).map_err(SetupError::Spi)?;

        // `ExclusiveDevice::new` only fails if setting CS fails, which can't
        // happen for a GPIO output.
        let device = match ExclusiveDevice::new(bus, cs, Delay::new()) {
            Ok(device) => device,
            Err(never) => match never {},
        };
        Ok(Self {
            inner: embedded_sdmmc::SdCard::new(device, Delay::new()),
            ready: Cell::new(false),
        })
    }

    /// Initialises the card if needed and returns its type, or `None` if no
    /// card answers.
    pub fn card_type(&self) -> Option<CardType> {
        // `embedded-sdmmc` tries for many seconds, blocking, if there is no
        // card: only let it start when one answers.
        if !self.ready.get() && !self.probe() {
            return None;
        }
        let card_type = self.inner.get_card_type();
        self.ready.set(card_type.is_some());
        card_type
    }

    /// Forgets the card and goes back to the identification clock, so that
    /// the next access identifies it again. Call it after an error: the card
    /// may have been pulled out or swapped.
    pub fn reset(&self) {
        self.ready.set(false);
        self.inner.mark_card_uninit();
        // Only fails for unsupported frequencies; this one was accepted before.
        let _ = self.set_clock(INIT_CLOCK);
    }

    /// Whether a card answers CMD0. Takes a few milliseconds. The card must
    /// be identified afterwards.
    fn probe(&self) -> bool {
        self.inner.spi(|device| {
            (0..PROBE_ATTEMPTS).any(|_| {
                // Clocks with CS high, as after power-up.
                if device.bus_mut().write(&[0xFF; 32]).is_err() {
                    return false;
                }
                let mut buf = [0xFF; CMD0.len() + 10];
                buf[..CMD0.len()].copy_from_slice(&CMD0);
                device
                    .transaction(&mut [Operation::TransferInPlace(&mut buf)])
                    .is_ok()
                    && buf[CMD0.len()..].contains(&R1_IDLE)
            })
        })
    }

    /// Identifies the card if that is still to be done.
    fn ensure_ready(&self) -> Result<(), SdCardError> {
        if self.ready.get() || self.card_type().is_some() {
            Ok(())
        } else {
            Err(SdCardError::CardNotFound)
        }
    }

    /// Reads the CSD register (initialising the card if needed).
    ///
    /// # Errors
    ///
    /// If no card answers or the register can't be read.
    pub fn info(&self) -> Result<CardInfo, SdCardError> {
        let raw = self.read_csd()?;
        let csd = Csd::new_unchecked(&raw).map_err(|_| SdCardError::RegisterReadError)?;
        Ok(CardInfo {
            capacity_bytes: csd.card_capacity_bytes(),
            csd_crc_ok: csd.verify_crc7(),
        })
    }

    /// Changes the SPI clock, usually to [`MAX_CLOCK`] once the card has
    /// been initialised.
    ///
    /// # Errors
    ///
    /// If the SPI driver rejects the frequency.
    pub fn set_clock(&self, clock: Rate) -> Result<(), ConfigError> {
        self.inner
            .spi(|device| device.bus_mut().apply_config(&spi_config(clock)))
    }

    /// Sends CMD9 and reads the 16-byte CSD in one SPI transaction (CS held
    /// low throughout).
    fn read_csd(&self) -> Result<[u8; 16], SdCardError> {
        if self.card_type().is_none() {
            return Err(SdCardError::CardNotFound);
        }
        // Command, then room for the R1 response (up to 8 bytes later), the
        // access delay before the data block, the block and its CRC.
        let mut buf = [0xFF; CMD9.len() + 64];
        buf[..CMD9.len()].copy_from_slice(&CMD9);
        self.inner
            .spi(|device| device.transaction(&mut [Operation::TransferInPlace(&mut buf)]))
            .map_err(|_| SdCardError::Transport)?;

        let reply = &buf[CMD9.len()..];
        let r1 = reply
            .iter()
            .position(|&b| b != 0xFF)
            .ok_or(SdCardError::TimeoutCommand(CmdId::CMD9_SendCsd))?;
        if reply[r1] != 0 {
            return Err(SdCardError::RegisterReadError);
        }
        let start = reply[r1 + 1..]
            .iter()
            .position(|&b| b == DATA_START)
            .map(|i| r1 + 1 + i + 1)
            .ok_or(SdCardError::TimeoutReadBuffer)?;
        reply
            .get(start..start + 16)
            .and_then(|csd| csd.try_into().ok())
            .ok_or(SdCardError::TimeoutReadBuffer)
    }
}

impl BlockDevice for SdCard<'_> {
    type Error = SdCardError;

    fn read(&self, blocks: &mut [Block], start: BlockIdx) -> Result<(), SdCardError> {
        self.ensure_ready()?;
        self.inner.read(blocks, start)
    }

    fn write(&self, blocks: &[Block], start: BlockIdx) -> Result<(), SdCardError> {
        self.ensure_ready()?;
        self.inner.write(blocks, start)
    }

    fn num_blocks(&self) -> Result<BlockCount, SdCardError> {
        let bytes = self.info()?.capacity_bytes;
        Ok(BlockCount((bytes / Block::LEN as u64) as u32))
    }
}

fn spi_config(clock: Rate) -> Config {
    Config::default().with_frequency(clock).with_mode(Mode::_0)
}
