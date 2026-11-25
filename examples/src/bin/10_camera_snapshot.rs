//! Demo 10: OV3660 camera snapshot.
//!
//! Starts the camera clock, checks the sensor (OV3660), configures it for
//! 640 x 480 JPEG and captures frames into a buffer in PSRAM. It logs the
//! size, dimensions (read from the JPEG header) and capture time of each
//! frame and the frame rate. With a FAT-formatted microSD card in the slot,
//! the last frame is saved as `SNAPnnnn.JPG` (numbered, never overwritten),
//! to open on a PC.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

extern crate alloc;

use alloc::{string::String, vec::Vec};
use core::fmt::Write as _;

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_backtrace as _;
use log::{info, warn};
use xiao_esp32s3_sense::{
    board,
    camera::{Camera, FrameSize},
    camera_pins, jpeg,
    sdcard::{
        MAX_CLOCK, SdCard,
        embedded_sdmmc::{Mode, TimeSource, Timestamp, VolumeIdx, VolumeManager},
    },
};
use xiao_esp32s3_sense_examples::demo::halt;

esp_bootloader_esp_idf::esp_app_desc!();

const FRAME_SIZE: FrameSize = FrameSize::Vga;
/// JPEG quality, 0 (best) to 63; esp32-camera's examples use 10-12.
const QUALITY: u8 = 12;
/// Frames captured for the statistics.
const FRAMES: u32 = 10;

/// The board has no battery-backed clock, so files get this timestamp.
struct FixedTime;

impl TimeSource for FixedTime {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 56,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 0,
            minutes: 0,
            seconds: 0,
        }
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    xiao_esp32s3_sense_examples::start!(p, "Demo 10: OV3660 camera snapshot");
    let psram = board::psram_heap(p.PSRAM);
    info!("PSRAM heap: {} KiB", psram / 1024);

    let sccb = match board::i2c_camera(p.I2C1, p.GPIO40, p.GPIO39) {
        Ok(i2c) => i2c,
        Err(e) => halt("camera I2C init failed", e).await,
    };
    let (w, h) = FRAME_SIZE.size();
    let started = Instant::now();
    let mut camera = match Camera::new(
        p.LCD_CAM,
        p.DMA_CH0,
        camera_pins!(p),
        sccb,
        FRAME_SIZE,
        QUALITY,
    )
    .await
    {
        Ok(camera) => camera,
        Err(e) => halt("camera init failed", e).await,
    };
    info!(
        "OV3660 configured for {w} x {h} JPEG, quality {QUALITY}, in {} ms",
        started.elapsed().as_millis()
    );

    // Let auto exposure and white balance settle.
    Timer::after(Duration::from_millis(1500)).await;

    let mut last = Vec::new();
    let mut total_bytes = 0usize;
    let first = Instant::now();
    for n in 1..=FRAMES {
        let t0 = Instant::now();
        match camera.capture().await {
            Ok(frame) => {
                let ms = t0.elapsed().as_millis();
                total_bytes += frame.len();
                info!(
                    "frame {n}: {} bytes, {:?} pixels, {ms} ms, starts {:02X?}",
                    frame.len(),
                    jpeg::dimensions(frame),
                    &frame[..frame.len().min(4)]
                );
                if n == FRAMES {
                    last = frame.to_vec();
                }
            }
            Err(e) => warn!("frame {n}: capture failed: {e:?}"),
        }
    }
    let ms = first.elapsed().as_millis().max(1);
    info!(
        "{FRAMES} frames in {ms} ms: {}.{} frames/s, average {} KiB",
        u64::from(FRAMES) * 1000 / ms,
        u64::from(FRAMES) * 10_000 / ms % 10,
        total_bytes / FRAMES as usize / 1024
    );

    if last.is_empty() {
        halt("no frame to save", "").await;
    }
    match save_to_sd(p.SPI2, p.GPIO7, p.GPIO8, p.GPIO9, p.GPIO21, &last) {
        Ok(name) => info!("Saved the last frame as {name} on the SD card"),
        Err(e) => warn!("Not saved to SD: {e}"),
    }
    info!("Done. Press R to take another snapshot.");
    loop {
        Timer::after_secs(3600).await;
    }
}

/// Writes `jpeg` to the first free `SNAPnnnn.JPG` in the card's root
/// directory and returns the name.
#[allow(
    clippy::large_stack_frames,
    reason = "the file system's block transfers are inlined here; called once from main"
)]
fn save_to_sd(
    spi: esp_hal::peripherals::SPI2<'_>,
    sck: esp_hal::peripherals::GPIO7<'_>,
    miso: esp_hal::peripherals::GPIO8<'_>,
    mosi: esp_hal::peripherals::GPIO9<'_>,
    cs: esp_hal::peripherals::GPIO21<'_>,
    jpeg: &[u8],
) -> Result<String, String> {
    let card = SdCard::new(spi, sck, miso, mosi, cs).map_err(|e| alloc::format!("{e:?}"))?;
    if card.card_type().is_none() {
        return Err("no card in the slot".into());
    }
    let _ = card.set_clock(MAX_CLOCK);
    let fs = VolumeManager::new(card, FixedTime);
    let err = |e| alloc::format!("{e:?}");
    let volume = fs.open_volume(VolumeIdx(0)).map_err(err)?;
    let root = volume.open_root_dir().map_err(err)?;
    for n in 1..10_000 {
        let mut name = String::new();
        let _ = write!(name, "SNAP{n:04}.JPG");
        if root.find_directory_entry(name.as_str()).is_ok() {
            continue;
        }
        let file = root
            .open_file_in_dir(name.as_str(), Mode::ReadWriteCreate)
            .map_err(err)?;
        file.write(jpeg).map_err(err)?;
        file.close().map_err(err)?;
        return Ok(name);
    }
    Err("all names SNAP0001..SNAP9999 are taken".into())
}
