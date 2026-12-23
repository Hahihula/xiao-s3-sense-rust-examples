//! The OV3660 camera on the Sense board, in JPEG mode.
//!
//! - The sensor is configured over SCCB (I2C, SDA GPIO40, SCL GPIO39, address
//!   0x3C) with 16-bit register addresses. Its init tables and frame-size
//!   logic are ported from Espressif's esp32-camera driver
//!   (<https://github.com/espressif/esp32-camera>, `sensors/ov3660.c`, which
//!   comes from the OpenMV project, MIT; `ov3660_settings.h`, Apache-2.0).
//! - The LCD_CAM peripheral generates the 20 MHz master clock XCLK (GPIO10)
//!   and receives the 8-bit DVP stream (PCLK GPIO13, VSYNC GPIO38, HREF
//!   GPIO47, data GPIO15/17/18/16/14/12/11/48) in data-enable mode, as
//!   ESP-IDF's `ll_cam` does on the S3.
//! - The DMA streams continuously into a small ring buffer in internal RAM
//!   ([`RING_BYTES`]). [`Camera::capture`] drains it and cuts out the next
//!   complete JPEG ([`crate::jpeg::FrameAssembler`]) into a frame buffer in
//!   PSRAM, so every frame the sensor sends can be used. When the ring
//!   overflows because nobody drained it, the camera stops; the next capture
//!   restarts it.

use core::alloc::Layout;

use embassy_time::{Duration, Instant, Timer};
use esp_alloc::MemoryCapability;
use esp_hal::{
    Blocking,
    dma::{DmaDescriptor, DmaRxStreamBuf, aligned::InternalMemory},
    i2c::master::{Error as I2cError, I2c},
    lcd_cam::{
        CamDmaRxChannel, LcdCam,
        cam::{self, Camera as Dvp, CameraTransfer, Config as DvpConfig},
    },
    peripherals::{
        GPIO10, GPIO11, GPIO12, GPIO13, GPIO14, GPIO15, GPIO16, GPIO17, GPIO18, GPIO38, GPIO47,
        GPIO48, LCD_CAM,
    },
};
use static_cell::ConstStaticCell;

use crate::{board::CAMERA_XCLK, board::i2c_addr, jpeg::FrameAssembler};

/// Bytes per DMA descriptor of the ring (at most 4095, a multiple of 4).
const RING_CHUNK: usize = 4000;
const RING_DESCRIPTORS: usize = 12;
/// Size of the DMA ring buffer in internal RAM (about 47 KiB). The sensor
/// sends up to 10 MB/s during a line, so the ring must be drained every few
/// milliseconds.
pub const RING_BYTES: usize = RING_CHUNK * RING_DESCRIPTORS;
/// Size of the frame buffer in PSRAM: the largest JPEG frame
/// [`Camera::capture`] returns. UXGA at quality 10 is about 250 KiB.
pub const MAX_FRAME_BYTES: usize = 512 * 1024;
/// The PID in registers 0x300A/0x300B.
pub const OV3660_PID: u16 = 0x3660;
/// How long a capture may take before it is given up.
const CAPTURE_TIMEOUT: Duration = Duration::from_secs(3);
/// How often a capture checks the ring for new data.
const POLL: Duration = Duration::from_micros(250);

/// The camera's parallel-bus pins. [`camera_pins!`](crate::camera_pins)
/// fills it in from the peripherals.
#[allow(missing_docs, reason = "the field names are the signal names")]
pub struct CameraPins<'d> {
    pub xclk: GPIO10<'d>,
    pub pclk: GPIO13<'d>,
    pub vsync: GPIO38<'d>,
    pub href: GPIO47<'d>,
    /// Y2..Y9 in the OV3660 data sheet.
    pub data: (
        GPIO15<'d>,
        GPIO17<'d>,
        GPIO18<'d>,
        GPIO16<'d>,
        GPIO14<'d>,
        GPIO12<'d>,
        GPIO11<'d>,
        GPIO48<'d>,
    ),
}

/// The [`CameraPins`] taken out of `esp_hal::peripherals::Peripherals`.
#[macro_export]
macro_rules! camera_pins {
    ($p:expr) => {
        $crate::camera::CameraPins {
            xclk: $p.GPIO10,
            pclk: $p.GPIO13,
            vsync: $p.GPIO38,
            href: $p.GPIO47,
            data: (
                $p.GPIO15, $p.GPIO17, $p.GPIO18, $p.GPIO16, $p.GPIO14, $p.GPIO12, $p.GPIO11,
                $p.GPIO48,
            ),
        }
    };
}

/// Output frame sizes (a subset of esp32-camera's table).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameSize {
    /// 320 x 240
    Qvga,
    /// 640 x 480
    Vga,
    /// 800 x 600
    Svga,
    /// 1024 x 768
    Xga,
    /// 1280 x 720
    Hd,
    /// 1600 x 1200
    Uxga,
    /// 1920 x 1080, cropped from the sensor (not scaled)
    Fhd,
    /// 2048 x 1536, the full sensor
    Qxga,
}

impl FrameSize {
    /// Width and height in pixels.
    #[must_use]
    pub const fn size(self) -> (u16, u16) {
        match self {
            FrameSize::Qvga => (320, 240),
            FrameSize::Vga => (640, 480),
            FrameSize::Svga => (800, 600),
            FrameSize::Xga => (1024, 768),
            FrameSize::Hd => (1280, 720),
            FrameSize::Uxga => (1600, 1200),
            FrameSize::Fhd => (1920, 1080),
            FrameSize::Qxga => (2048, 1536),
        }
    }

    /// All sizes, smallest first.
    pub const ALL: [FrameSize; 8] = [
        FrameSize::Qvga,
        FrameSize::Vga,
        FrameSize::Svga,
        FrameSize::Xga,
        FrameSize::Hd,
        FrameSize::Uxga,
        FrameSize::Fhd,
        FrameSize::Qxga,
    ];

    /// Lower-case name, as in esp32-camera (`"vga"`, `"hd"`, ...).
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            FrameSize::Qvga => "qvga",
            FrameSize::Vga => "vga",
            FrameSize::Svga => "svga",
            FrameSize::Xga => "xga",
            FrameSize::Hd => "hd",
            FrameSize::Uxga => "uxga",
            FrameSize::Fhd => "fhd",
            FrameSize::Qxga => "qxga",
        }
    }

    /// The size called `name` (see [`FrameSize::name`]).
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|s| s.name() == name)
    }

    /// The sensor window for the frame's aspect ratio (`ratio_table`).
    const fn window(self) -> Window {
        match self {
            FrameSize::Hd | FrameSize::Fhd => RATIO_16X9,
            _ => RATIO_4X3,
        }
    }
}

/// One row of esp32-camera's `ratio_table`.
struct Window {
    max_w: u16,
    max_h: u16,
    start_x: u16,
    start_y: u16,
    end_x: u16,
    end_y: u16,
    total_x: u16,
    total_y: u16,
}

const RATIO_4X3: Window = Window {
    max_w: 2048,
    max_h: 1536,
    start_x: 0,
    start_y: 0,
    end_x: 2079,
    end_y: 1547,
    total_x: 2300,
    total_y: 1564,
};
const RATIO_16X9: Window = Window {
    max_w: 1920,
    max_h: 1080,
    start_x: 64,
    start_y: 242,
    end_x: 2015,
    end_y: 1333,
    total_x: 2172,
    total_y: 1322,
};

/// Errors from the camera.
#[derive(Debug)]
pub enum Error {
    /// The sensor didn't answer on SCCB.
    Sccb(I2cError),
    /// A sensor with another PID answered.
    WrongSensor(u16),
    /// The LCD_CAM configuration was rejected.
    Config(cam::ConfigError),
    /// The frame buffer couldn't be allocated in PSRAM (is PSRAM in the heap?).
    NoMemory,
    /// The DMA rejected the buffer or the transfer.
    Dma(esp_hal::dma::DmaError),
    /// The DMA buffer couldn't be set up.
    DmaBuf(esp_hal::dma::DmaBufError),
    /// No complete frame arrived in time.
    Timeout,
    /// The camera is unusable after an earlier error.
    Broken,
}

impl From<I2cError> for Error {
    fn from(e: I2cError) -> Self {
        Self::Sccb(e)
    }
}

/// The OV3660 sensor's control interface.
pub struct Ov3660<'d> {
    sccb: I2c<'d, Blocking>,
}

impl<'d> Ov3660<'d> {
    /// Wraps the SCCB bus ([`crate::board::i2c_camera`]). XCLK must run
    /// before the sensor answers.
    pub fn new(sccb: I2c<'d, Blocking>) -> Self {
        Self { sccb }
    }

    /// Reads an 8-bit register. SCCB has no repeated start, so the address
    /// write and the read are separate transfers.
    ///
    /// # Errors
    ///
    /// If the sensor doesn't acknowledge.
    pub fn read(&mut self, reg: u16) -> Result<u8, I2cError> {
        self.sccb.write(i2c_addr::OV3660, &reg.to_be_bytes())?;
        let mut value = [0u8];
        self.sccb.read(i2c_addr::OV3660, &mut value)?;
        Ok(value[0])
    }

    /// Writes an 8-bit register.
    ///
    /// # Errors
    ///
    /// If the sensor doesn't acknowledge.
    pub fn write(&mut self, reg: u16, value: u8) -> Result<(), I2cError> {
        let [hi, lo] = reg.to_be_bytes();
        self.sccb.write(i2c_addr::OV3660, &[hi, lo, value])
    }

    /// Reads the product ID (0x3660 for an OV3660).
    ///
    /// # Errors
    ///
    /// If the sensor doesn't acknowledge.
    pub fn pid(&mut self) -> Result<u16, I2cError> {
        Ok(u16::from_be_bytes([self.read(0x300A)?, self.read(0x300B)?]))
    }

    fn write_pair(&mut self, reg: u16, value: u16) -> Result<(), I2cError> {
        let [hi, lo] = value.to_be_bytes();
        self.write(reg, hi)?;
        self.write(reg + 1, lo)
    }

    fn write_xy(&mut self, reg: u16, x: u16, y: u16) -> Result<(), I2cError> {
        self.write_pair(reg, x)?;
        self.write_pair(reg + 2, y)
    }

    fn update(&mut self, reg: u16, mask: u8, set: bool) -> Result<(), I2cError> {
        let old = self.read(reg)?;
        self.write(reg, if set { old | mask } else { old & !mask })
    }

    async fn write_table(&mut self, table: &[(u16, u8)]) -> Result<(), I2cError> {
        for &(reg, value) in table {
            if reg == DELAY {
                Timer::after_millis(u64::from(value)).await;
            } else {
                self.write(reg, value)?;
            }
        }
        Ok(())
    }

    /// Resets the sensor and configures it for JPEG at `size` with JPEG
    /// quality `quality` (0 = best, 63 = smallest files; esp32-camera's
    /// examples use 10-12).
    ///
    /// # Errors
    ///
    /// If a register write isn't acknowledged.
    pub async fn init_jpeg(&mut self, size: FrameSize, quality: u8) -> Result<(), I2cError> {
        // reset(): software reset, defaults, auto-exposure target level 0.
        self.write(SYSTEM_CTRL0, 0x82)?;
        Timer::after_millis(100).await;
        self.write_table(DEFAULT_REGS).await?;
        self.set_ae_level_0()?;
        Timer::after_millis(100).await;

        // set_pixformat(JPEG).
        self.write_table(JPEG_REGS).await?;
        self.set_frame_size(size)?;
        self.set_quality(quality)
    }

    /// Sets the JPEG quality, 0 (best) to 63 (smallest files).
    ///
    /// # Errors
    ///
    /// If the register write isn't acknowledged.
    pub fn set_quality(&mut self, quality: u8) -> Result<(), I2cError> {
        self.write(COMPRESSION_CTRL07, quality & 0x3F)
    }

    /// esp32-camera's `set_ae_level(0)`: target 55, ±8 %, fast zone ×2.
    fn set_ae_level_0(&mut self) -> Result<(), I2cError> {
        let target: u16 = 55;
        let low = target * 23 / 25;
        let high = target * 27 / 25;
        let fast_low = low >> 1;
        let fast_high = (high << 1).min(255);
        for (reg, value) in [
            (0x3a0f, high),
            (0x3a10, low),
            (0x3a1b, high),
            (0x3a1e, low),
            (0x3a11, fast_high),
            (0x3a1f, fast_low),
        ] {
            self.write(reg, value as u8)?;
        }
        Ok(())
    }

    /// Sets the length of a frame in sensor lines, blanking included (the
    /// VTS register). More lines than [`set_frame_size`](Self::set_frame_size)
    /// sets lower the frame rate in proportion: VGA has 783 lines and sends
    /// 27.7 frames/s. The picture itself is read out as fast as before,
    /// followed by a longer pause. The next `set_frame_size` undoes it.
    ///
    /// # Errors
    ///
    /// If a register write isn't acknowledged.
    pub fn set_total_lines(&mut self, lines: u16) -> Result<(), I2cError> {
        self.write_pair(Y_TOTAL_SIZE_H, lines)
    }

    /// esp32-camera's `set_framesize()` for JPEG with a 20 MHz XCLK.
    ///
    /// # Errors
    ///
    /// If a register write isn't acknowledged.
    pub fn set_frame_size(&mut self, size: FrameSize) -> Result<(), I2cError> {
        let (w, h) = size.size();
        let win = size.window();
        let binning = w <= win.max_w / 2 && h <= win.max_h / 2;
        let scale =
            !((w == win.max_w && h == win.max_h) || (w == win.max_w / 2 && h == win.max_h / 2));

        self.write_xy(X_ADDR_ST_H, win.start_x, win.start_y)?;
        self.write_xy(X_ADDR_END_H, win.end_x, win.end_y)?;
        self.write_xy(X_OUTPUT_SIZE_H, w, h)?;
        if binning {
            self.write_xy(X_TOTAL_SIZE_H, win.total_x, win.total_y / 2 + 1)?;
            self.write_xy(X_OFFSET_H, 8, 2)?;
        } else {
            self.write_xy(X_TOTAL_SIZE_H, win.total_x, win.total_y)?;
            self.write_xy(X_OFFSET_H, 16, 6)?;
        }
        self.update(ISP_CONTROL_01, 0x20, scale)?;

        // set_image_options(): JPEG compression, binning, no flip/mirror.
        let (reg20, reg21, reg4514) = if binning {
            (0x01, 0x20 | 0x01, 0xaa)
        } else {
            (0x40, 0x20, 0x88)
        };
        self.write(TIMING_TC_REG20, reg20)?;
        self.write(TIMING_TC_REG21, reg21)?;
        self.write(0x4514, reg4514)?;
        let (r4520, increment) = if binning { (0x0b, 0x31) } else { (0xb0, 0x11) };
        self.write(0x4520, r4520)?;
        self.write(X_INCREMENT, increment)?;
        self.write(Y_INCREMENT, increment)?;

        // set_pll(): 50 MHz SYSCLK and 10 MHz PCLK (40 MHz for the full
        // sensor), from a 20 MHz XCLK.
        let (multiplier, pclk_div) = if size == FrameSize::Qxga {
            (24, 8)
        } else {
            (30, 10)
        };
        self.write(SC_PLLS_CTRL0, 0x00)?; // no bypass
        self.write(SC_PLLS_CTRL1, multiplier)?;
        self.write(SC_PLLS_CTRL2, 0x10 | 1)?; // system divider 1
        self.write(SC_PLLS_CTRL3, 3 << 4)?; // pre-divider 3, seld5 1, root 1x
        self.write(PCLK_RATIO, pclk_div)?;
        self.write(VFIFO_CTRL0C, 0x22) // manual PCLK ratio
    }
}

/// The receiver's state.
enum State<'d> {
    /// Not receiving.
    Idle(Dvp<'d>, DmaRxStreamBuf),
    /// Streaming into the ring buffer.
    Running(CameraTransfer<'d, DmaRxStreamBuf>),
    /// Lost after a failed restart (never happens in practice).
    Broken,
}

/// The camera: sensor plus LCD_CAM receiver streaming into a DMA ring in
/// internal RAM, and a frame buffer in PSRAM.
pub struct Camera<'d> {
    sensor: Ov3660<'d>,
    state: State<'d>,
    frame: &'static mut [u8],
    assembler: FrameAssembler,
    /// Stream bytes after the end of the last frame, taken out of the ring
    /// with it: `carry[carry_start..carry_end]` comes before the ring's data.
    carry: &'static mut [u8],
    carry_start: usize,
    carry_end: usize,
    /// Times the stream stopped because the ring overflowed.
    restarts: u32,
}

/// A frame from [`Camera::capture_frame`].
#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    /// The JPEG image.
    pub jpeg: &'a [u8],
    /// The stream was (re)started while waiting for this frame, after an
    /// overflow of the ring buffer (or on the first capture).
    pub after_restart: bool,
}

impl<'d> Camera<'d> {
    /// Starts XCLK, checks the sensor's PID and configures it for JPEG at
    /// `size` and `quality` (see [`Ov3660::init_jpeg`]). PSRAM must already
    /// be in the heap ([`crate::board::psram_heap`]): the frame buffer of
    /// [`MAX_FRAME_BYTES`] is allocated there. Call at most once (the DMA
    /// ring and its descriptors are static).
    ///
    /// # Errors
    ///
    /// If the sensor doesn't answer or isn't an OV3660, or if the LCD_CAM,
    /// buffer or DMA setup fails.
    pub async fn new(
        lcd_cam: LCD_CAM<'d>,
        dma: impl CamDmaRxChannel<'d>,
        pins: CameraPins<'d>,
        sccb: I2c<'d, Blocking>,
        size: FrameSize,
        quality: u8,
    ) -> Result<Self, Error> {
        let lcd_cam = LcdCam::new(lcd_cam);
        // As in ESP-IDF: data-enable mode, VSYNC filter.
        let config = DvpConfig::default()
            .with_frequency(CAMERA_XCLK)
            .with_vsync_filter_threshold(cam::VsyncFilterThreshold::Four);
        let (d0, d1, d2, d3, d4, d5, d6, d7) = pins.data;
        let dvp = Dvp::new(lcd_cam.cam, dma, config)
            .map_err(Error::Config)?
            .with_master_clock(pins.xclk)
            .with_pixel_clock(pins.pclk)
            .with_vsync(pins.vsync)
            .with_h_enable(pins.href)
            .with_data0(d0)
            .with_data1(d1)
            .with_data2(d2)
            .with_data3(d3)
            .with_data4(d4)
            .with_data5(d5)
            .with_data6(d6)
            .with_data7(d7);
        // The sensor needs XCLK for a while before it answers.
        Timer::after_millis(20).await;

        let mut sensor = Ov3660::new(sccb);
        let pid = sensor.pid()?;
        if pid != OV3660_PID {
            return Err(Error::WrongSensor(pid));
        }
        sensor.init_jpeg(size, quality).await?;

        Ok(Self {
            sensor,
            state: State::Idle(dvp, ring_buffer()?),
            frame: psram_buffer(MAX_FRAME_BYTES)?,
            assembler: FrameAssembler::new(),
            carry: psram_buffer(RING_BYTES)?,
            carry_start: 0,
            carry_end: 0,
            restarts: 0,
        })
    }

    /// The sensor, for register access.
    pub fn sensor(&mut self) -> &mut Ov3660<'d> {
        &mut self.sensor
    }

    /// Switches to another frame size and JPEG quality without resetting the
    /// sensor, as esp32-camera's `set_framesize` does. The first frames after
    /// a switch may still have the old size.
    ///
    /// # Errors
    ///
    /// If a register write isn't acknowledged.
    pub fn configure(&mut self, size: FrameSize, quality: u8) -> Result<(), Error> {
        self.sensor.set_frame_size(size)?;
        self.sensor.set_quality(quality)?;
        Ok(())
    }

    /// How often the stream was restarted because the ring buffer
    /// overflowed: between captures (normal when frames aren't needed
    /// continuously) or because the ring wasn't drained fast enough.
    #[must_use]
    pub fn restarts(&self) -> u32 {
        self.restarts
    }

    /// JPEG frames dropped because they were larger than
    /// [`MAX_FRAME_BYTES`].
    #[must_use]
    pub fn dropped(&self) -> u32 {
        self.assembler.dropped()
    }

    /// Returns the next complete JPEG frame from the stream.
    ///
    /// Called in a loop, it returns every frame the sensor sends. After a
    /// pause the stream has stopped (the ring overflowed); it is restarted
    /// and the first complete frame after that is returned, so a frame is
    /// never older than the ring buffer's few milliseconds of data.
    ///
    /// # Errors
    ///
    /// [`Error::Timeout`] if no complete frame arrives within 3 s, DMA
    /// errors, or [`Error::Broken`] after an unrecoverable error.
    pub async fn capture(&mut self) -> Result<&[u8], Error> {
        Ok(self.capture_frame().await?.jpeg)
    }

    /// Like [`Camera::capture`], and also tells whether the stream was
    /// restarted for this frame.
    ///
    /// # Errors
    ///
    /// See [`Camera::capture`].
    pub async fn capture_frame(&mut self) -> Result<Frame<'_>, Error> {
        let started = Instant::now();
        let mut after_restart = false;
        let len = loop {
            if started.elapsed() > CAPTURE_TIMEOUT {
                return Err(Error::Timeout);
            }
            after_restart |= self.ensure_running()?;
            // Bytes left over from the last read come first.
            if self.carry_start < self.carry_end {
                let (used, frame) = self
                    .assembler
                    .push(self.frame, &self.carry[self.carry_start..self.carry_end]);
                self.carry_start += used;
                if let Some(len) = frame {
                    break len;
                }
                continue;
            }
            let State::Running(transfer) = &mut self.state else {
                return Err(Error::Broken);
            };
            let data = transfer.peek();
            if data.is_empty() {
                Timer::after(POLL).await;
                continue;
            }
            let (used, frame) = self.assembler.push(self.frame, data);
            // Always take everything that was peeked: esp-hal 1.2.2's
            // `DmaRxStreamBufView::peek` returns the wrong bytes after a
            // partial `consume` in the ring's last descriptor (it ignores
            // the offset there). The rest waits in `carry`.
            let rest = &data[used..];
            self.carry[..rest.len()].copy_from_slice(rest);
            self.carry_start = 0;
            self.carry_end = rest.len();
            let taken = data.len();
            transfer.consume(taken);
            if let Some(len) = frame {
                break len;
            }
        };
        Ok(Frame {
            jpeg: &self.frame[..len],
            after_restart,
        })
    }

    /// Starts the stream if it isn't running, or restarts it if it stopped.
    /// Returns whether it (re)started.
    fn ensure_running(&mut self) -> Result<bool, Error> {
        match &self.state {
            State::Running(transfer) if !transfer.is_done() => return Ok(false),
            State::Broken => return Err(Error::Broken),
            _ => {}
        }
        let (dvp, buf) = match core::mem::replace(&mut self.state, State::Broken) {
            State::Running(transfer) => {
                self.restarts = self.restarts.wrapping_add(1);
                transfer.stop()
            }
            State::Idle(dvp, buf) => (dvp, buf),
            State::Broken => return Err(Error::Broken),
        };
        // The data after the gap doesn't continue the partial frame.
        self.assembler.reset();
        self.carry_start = 0;
        self.carry_end = 0;
        match dvp.receive(buf) {
            Ok(transfer) => {
                self.state = State::Running(transfer);
                Ok(true)
            }
            Err((e, dvp, buf)) => {
                self.state = State::Idle(dvp, buf);
                Err(Error::Dma(e))
            }
        }
    }
}

/// The DMA ring buffer in internal RAM, with its static descriptors.
fn ring_buffer() -> Result<DmaRxStreamBuf, Error> {
    static DESCRIPTORS: ConstStaticCell<InternalMemory<[DmaDescriptor; RING_DESCRIPTORS]>> =
        ConstStaticCell::new(InternalMemory::new(
            [DmaDescriptor::EMPTY; RING_DESCRIPTORS],
        ));
    static RING: ConstStaticCell<InternalMemory<[u8; RING_BYTES]>> =
        ConstStaticCell::new(InternalMemory::new([0; RING_BYTES]));

    DmaRxStreamBuf::new(
        DESCRIPTORS.take().get_mut().unsize(),
        RING.take().get_mut().unsize(),
    )
    .map_err(Error::DmaBuf)
}

/// Allocates a buffer of `len` bytes in PSRAM.
fn psram_buffer(len: usize) -> Result<&'static mut [u8], Error> {
    let layout = Layout::from_size_align(len, 4).map_err(|_| Error::NoMemory)?;
    // SAFETY: the layout has a non-zero size.
    let ptr = unsafe { esp_alloc::HEAP.alloc_caps(MemoryCapability::External.into(), layout) };
    if ptr.is_null() {
        return Err(Error::NoMemory);
    }
    // SAFETY: a fresh allocation of `len` bytes, zeroed before use and
    // never freed, so it can be borrowed for 'static.
    unsafe {
        ptr.write_bytes(0, len);
        Ok(core::slice::from_raw_parts_mut(ptr, len))
    }
}

// --- Registers and tables, from esp32-camera's ov3660_regs.h / ov3660_settings.h ---

/// Pseudo register: delay for `value` ms.
const DELAY: u16 = 0xFFFF;

const SYSTEM_CTRL0: u16 = 0x3008;
const DRIVE_CAPABILITY: u16 = 0x302c;
const SC_PLLS_CTRL0: u16 = 0x303a;
const SC_PLLS_CTRL1: u16 = 0x303b;
const SC_PLLS_CTRL2: u16 = 0x303c;
const SC_PLLS_CTRL3: u16 = 0x303d;
const X_ADDR_ST_H: u16 = 0x3800;
const X_ADDR_END_H: u16 = 0x3804;
const X_OUTPUT_SIZE_H: u16 = 0x3808;
const X_TOTAL_SIZE_H: u16 = 0x380c;
const Y_TOTAL_SIZE_H: u16 = 0x380e;
const X_OFFSET_H: u16 = 0x3810;
const X_INCREMENT: u16 = 0x3814;
const Y_INCREMENT: u16 = 0x3815;
const TIMING_TC_REG20: u16 = 0x3820;
const TIMING_TC_REG21: u16 = 0x3821;
const PCLK_RATIO: u16 = 0x3824;
const FORMAT_CTRL00: u16 = 0x4300;
const COMPRESSION_CTRL07: u16 = 0x4407;
const COMPRESSION_CTRL0E: u16 = 0x440e;
const VFIFO_CTRL0C: u16 = 0x460c;
const CLOCK_POL_CONTROL: u16 = 0x4740;
const ISP_CONTROL_01: u16 = 0x5001;
const FORMAT_CTRL: u16 = 0x501f;

/// `sensor_fmt_jpeg`.
const JPEG_REGS: &[(u16, u8)] = &[
    (FORMAT_CTRL, 0x00),   // YUV422
    (FORMAT_CTRL00, 0x30), // YUYV
    (0x3002, 0x00),
    (0x3006, 0xff),
    (0x471c, 0x50),
];

/// `sensor_default_regs`.
#[rustfmt::skip]
const DEFAULT_REGS: &[(u16, u8)] = &[
    (SYSTEM_CTRL0, 0x82), // software reset
    (DELAY, 10),

    (0x3103, 0x13),
    (SYSTEM_CTRL0, 0x42),
    (0x3017, 0xff),
    (0x3018, 0xff),
    (DRIVE_CAPABILITY, 0xc3),
    (CLOCK_POL_CONTROL, 0x21),

    (0x3611, 0x01), (0x3612, 0x2d),

    (0x3032, 0x00), (0x3614, 0x80), (0x3618, 0x00), (0x3619, 0x75),
    (0x3622, 0x80), (0x3623, 0x00), (0x3624, 0x03), (0x3630, 0x52),
    (0x3632, 0x07), (0x3633, 0xd2), (0x3704, 0x80), (0x3708, 0x66),
    (0x3709, 0x12), (0x370b, 0x12), (0x3717, 0x00), (0x371b, 0x60),
    (0x371c, 0x00), (0x3901, 0x13),

    (0x3600, 0x08), (0x3620, 0x43), (0x3702, 0x20), (0x3739, 0x48),
    (0x3730, 0x20), (0x370c, 0x0c),

    (0x3a18, 0x00), (0x3a19, 0xf8),

    (0x3000, 0x10), (0x3004, 0xef),

    (0x6700, 0x05), (0x6701, 0x19), (0x6702, 0xfd), (0x6703, 0xd1),
    (0x6704, 0xff), (0x6705, 0xff),

    (0x3c01, 0x80), (0x3c00, 0x04),
    (0x3a08, 0x00), (0x3a09, 0x62), // 50 Hz band width step
    (0x3a0e, 0x08),                 // 50 Hz max bands in one frame
    (0x3a0a, 0x00), (0x3a0b, 0x52), // 60 Hz band width step
    (0x3a0d, 0x09),                 // 60 Hz max bands in one frame

    (0x3a00, 0x3a), // night mode off
    (0x3a14, 0x09), (0x3a15, 0x30), (0x3a02, 0x09), (0x3a03, 0x30),

    (COMPRESSION_CTRL0E, 0x08),
    (0x4520, 0x0b), (0x460b, 0x37), (0x4713, 0x02), (0x471c, 0xd0),
    (0x5086, 0x00),

    (0x5002, 0x00), (0x501f, 0x00),

    (SYSTEM_CTRL0, 0x02),

    (0x5180, 0xff), (0x5181, 0xf2), (0x5182, 0x00), (0x5183, 0x14),
    (0x5184, 0x25), (0x5185, 0x24), (0x5186, 0x16), (0x5187, 0x16),
    (0x5188, 0x16), (0x5189, 0x68), (0x518a, 0x60), (0x518b, 0xe0),
    (0x518c, 0xb2), (0x518d, 0x42), (0x518e, 0x35), (0x518f, 0x56),
    (0x5190, 0x56), (0x5191, 0xf8), (0x5192, 0x04), (0x5193, 0x70),
    (0x5194, 0xf0), (0x5195, 0xf0), (0x5196, 0x03), (0x5197, 0x01),
    (0x5198, 0x04), (0x5199, 0x12), (0x519a, 0x04), (0x519b, 0x00),
    (0x519c, 0x06), (0x519d, 0x82), (0x519e, 0x38),

    (0x5381, 0x1d), (0x5382, 0x60), (0x5383, 0x03), (0x5384, 0x0c),
    (0x5385, 0x78), (0x5386, 0x84), (0x5387, 0x7d), (0x5388, 0x6b),
    (0x5389, 0x12), (0x538a, 0x01), (0x538b, 0x98),

    (0x5480, 0x01),

    (0x5000, 0xa7),
    (0x5800, 0x0C), (0x5801, 0x09), (0x5802, 0x0C), (0x5803, 0x0C),
    (0x5804, 0x0D), (0x5805, 0x17), (0x5806, 0x06), (0x5807, 0x05),
    (0x5808, 0x04), (0x5809, 0x06), (0x580a, 0x09), (0x580b, 0x0E),
    (0x580c, 0x05), (0x580d, 0x01), (0x580e, 0x01), (0x580f, 0x01),
    (0x5810, 0x05), (0x5811, 0x0D), (0x5812, 0x05), (0x5813, 0x01),
    (0x5814, 0x01), (0x5815, 0x01), (0x5816, 0x05), (0x5817, 0x0D),
    (0x5818, 0x08), (0x5819, 0x06), (0x581a, 0x05), (0x581b, 0x07),
    (0x581c, 0x0B), (0x581d, 0x0D), (0x581e, 0x12), (0x581f, 0x0D),
    (0x5820, 0x0E), (0x5821, 0x10), (0x5822, 0x10), (0x5823, 0x1E),
    (0x5824, 0x53), (0x5825, 0x15), (0x5826, 0x05), (0x5827, 0x14),
    (0x5828, 0x54), (0x5829, 0x25), (0x582a, 0x33), (0x582b, 0x33),
    (0x582c, 0x34), (0x582d, 0x16), (0x582e, 0x24), (0x582f, 0x41),
    (0x5830, 0x50), (0x5831, 0x42), (0x5832, 0x15), (0x5833, 0x25),
    (0x5834, 0x34), (0x5835, 0x33), (0x5836, 0x24), (0x5837, 0x26),
    (0x5838, 0x54), (0x5839, 0x25), (0x583a, 0x15), (0x583b, 0x25),
    (0x583c, 0x53), (0x583d, 0xCF),

    (0x3a0f, 0x30), (0x3a10, 0x28), (0x3a1b, 0x30), (0x3a1e, 0x28),
    (0x3a11, 0x60), (0x3a1f, 0x14),

    (0x5302, 0x28), (0x5303, 0x20),

    (0x5306, 0x1c), // de-noise offset 1
    (0x5307, 0x28), // de-noise offset 2

    (0x4002, 0xc5), (0x4003, 0x81), (0x4005, 0x12),

    (0x5688, 0x11), (0x5689, 0x11), (0x568a, 0x11), (0x568b, 0x11),
    (0x568c, 0x11), (0x568d, 0x11), (0x568e, 0x11), (0x568f, 0x11),

    (0x5580, 0x06), (0x5588, 0x00), (0x5583, 0x40), (0x5584, 0x2c),

    (ISP_CONTROL_01, 0x83), // colour matrix, AWB and SDE on
];
