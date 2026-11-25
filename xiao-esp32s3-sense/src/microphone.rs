//! The PDM microphone on the Sense board (MSM261D3526H1CPM): clock on GPIO42,
//! data on GPIO41.
//!
//! I2S0 receives the PDM bit stream and its hardware PDM-to-PCM filter turns
//! it into 16-bit mono samples, which the DMA writes into a ring buffer.
//! [`Microphone::read`] hands them out.
//!
//! The ESP32-S3's PDM receiver has no high-pass filter (esp-hal enables one
//! only on the ESP32-P4), so the samples carry a DC offset; remove it in
//! software (the demos' `level::DcBlocker`).
//!
//! GPIO41/42 also appear as the D11/D12 pads on the back of the board.

use esp_hal::{
    Async,
    dma::DmaRxStreamBuf,
    dma_rx_stream_buffer,
    i2s::master::{
        ConfigError, Error as I2sError, I2s, I2sMasterDmaChannel, I2sRxDmaTransfer, PdmConfig,
        PdmRxConfig, PdmSlotMode,
    },
    peripherals::{GPIO41, GPIO42, I2S0},
    time::Rate,
};

/// Bytes per sample (16-bit mono).
const SAMPLE_BYTES: usize = 2;
/// Size of the DMA ring buffer: 256 ms at 16 kHz.
const RING_BYTES: usize = 8192;

/// Errors from the microphone stream.
#[derive(Debug)]
pub enum Error {
    /// The I2S configuration was rejected.
    Config(ConfigError),
    /// Starting the transfer failed.
    I2s(I2sError),
    /// The ring overflowed and the DMA stopped. The stream has been
    /// restarted; the next call works again.
    Dma(esp_hal::dma::DmaError),
    /// Restarting after a DMA error failed; the stream is gone.
    Stopped,
}

/// A running microphone stream.
pub struct Microphone<'d> {
    /// `None` only if restarting after an error failed.
    transfer: Option<I2sRxDmaTransfer<'d, Async, DmaRxStreamBuf>>,
    /// First byte of a sample that was split between two DMA descriptors.
    partial: Option<u8>,
}

impl<'d> Microphone<'d> {
    /// Starts the PDM clock and the receive stream at `sample_rate` (8 to
    /// 48 kHz; the microphone gets a clock of 64 × `sample_rate`).
    ///
    /// # Errors
    ///
    /// If the I2S configuration is rejected or the transfer can't start.
    pub fn new(
        i2s: I2S0<'d>,
        dma: impl I2sMasterDmaChannel<'d, I2S0<'d>>,
        clk: GPIO42<'d>,
        data: GPIO41<'d>,
        sample_rate: Rate,
    ) -> Result<Self, Error> {
        let config =
            PdmConfig::rx_only(PdmRxConfig::new_pcm_default(sample_rate, PdmSlotMode::Mono));
        let i2s = I2s::new_pdm(i2s, dma, config)
            .map_err(Error::Config)?
            .into_async();
        let rx = i2s.i2s_rx.with_clk(clk).with_din(data).build();
        let buf = dma_rx_stream_buffer!(RING_BYTES, 1024);
        let transfer = rx.read(buf).map_err(|(e, _, _)| Error::I2s(e))?;
        Ok(Self {
            transfer: Some(transfer),
            partial: None,
        })
    }

    /// Waits for recorded data and passes each sample to `sample`. Returns
    /// the number of samples. Has to be called often enough that the ring
    /// (256 ms at 16 kHz) never fills up.
    ///
    /// # Errors
    ///
    /// If the ring overflowed, the DMA stops with an error. The stream is
    /// then restarted and [`Error::Dma`] returned, so the caller can log the
    /// gap; the next call records again. [`Error::Stopped`] if restarting
    /// failed.
    pub async fn read(&mut self, mut sample: impl FnMut(i16)) -> Result<usize, Error> {
        let transfer = self.transfer.as_mut().ok_or(Error::Stopped)?;
        if let Err(e) = transfer.wait_for_available_async().await {
            self.restart()?;
            return Err(Error::Dma(e));
        }
        let transfer = self.transfer.as_mut().ok_or(Error::Stopped)?;
        let mut count = 0;
        loop {
            let data = transfer.peek();
            if data.is_empty() {
                break;
            }
            let len = data.len();
            let mut rest = data;
            // A descriptor doesn't always end on a sample boundary.
            if let Some(lo) = self.partial.take() {
                sample(i16::from_le_bytes([lo, rest[0]]));
                count += 1;
                rest = &rest[1..];
            }
            let (samples, tail) = rest.as_chunks::<SAMPLE_BYTES>();
            for &s in samples {
                sample(i16::from_le_bytes(s));
            }
            count += samples.len();
            self.partial = tail.first().copied();
            // Always consume everything, or the ring stops draining.
            transfer.consume(len);
        }
        Ok(count)
    }

    /// Stops the dead transfer and starts a new one on the same ring.
    fn restart(&mut self) -> Result<(), Error> {
        let transfer = self.transfer.take().ok_or(Error::Stopped)?;
        let (rx, buf) = transfer.stop();
        self.partial = None;
        let transfer = rx.read(buf).map_err(|(e, _, _)| Error::I2s(e))?;
        self.transfer = Some(transfer);
        Ok(())
    }
}
