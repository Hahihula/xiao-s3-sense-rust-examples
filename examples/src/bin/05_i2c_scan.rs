//! Demo 05: I2C buses and camera detection.
//!
//! Scans the two I2C buses of the board:
//!
//! - the header bus on D4 (SDA, GPIO5) / D5 (SCL, GPIO6), the Grove I2C of
//!   the XIAO expansion boards: plug in any I2C module to see it;
//! - the camera bus (SCCB) on GPIO40 (SDA) / GPIO39 (SCL) of the Sense board.
//!
//! The camera bus is scanned twice: without the camera clock (the camera
//! doesn't answer) and with the 20 MHz XCLK from the LCD_CAM peripheral on
//! GPIO10. The camera's chip ID is then read and the sensor named (OV3660
//! expected, OV2640/OV5640 recognised).

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use esp_backtrace as _;
use esp_hal::{
    Blocking,
    i2c::master::{AcknowledgeCheckFailedReason, Error as I2cError, I2c},
    lcd_cam::{
        LcdCam,
        cam::{Camera, Config as CamConfig},
    },
};
use log::{info, warn};
use xiao_esp32s3_sense::board::{self, CAMERA_XCLK, i2c_addr};
use xiao_esp32s3_sense_examples::demo::halt;

esp_bootloader_esp_idf::esp_app_desc!();

/// Address of the OV2640 (older Sense boards), which has 8-bit registers.
const OV2640_ADDR: u8 = 0x30;

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    xiao_esp32s3_sense_examples::start!(peripherals, "Demo 05: I2C scan and camera detection");

    // --- Header I2C (Grove) ---
    match board::i2c_header(peripherals.I2C0, peripherals.GPIO5, peripherals.GPIO6) {
        Ok(mut i2c) => {
            info!("Header I2C (SDA D4/GPIO5, SCL D5/GPIO6):");
            let found = scan(&mut i2c);
            if found == 0 {
                info!(
                    "  nothing found (plug in a Grove I2C module; the XIAO has no pull-ups here)"
                );
            }
        }
        Err(e) => warn!("header I2C init failed: {e:?}"),
    }

    // --- Camera SCCB ---
    let mut sccb = match board::i2c_camera(peripherals.I2C1, peripherals.GPIO40, peripherals.GPIO39)
    {
        Ok(i2c) => i2c,
        Err(e) => halt("camera I2C init failed", e).await,
    };
    info!("Camera bus (SDA GPIO40, SCL GPIO39), camera clock off:");
    scan(&mut sccb);

    // The LCD_CAM camera interface drives XCLK as soon as it is configured.
    let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
    let _xclk = match Camera::new(
        lcd_cam.cam,
        peripherals.DMA_CH0,
        CamConfig::default().with_frequency(CAMERA_XCLK),
    ) {
        Ok(cam) => cam.with_master_clock(peripherals.GPIO10),
        Err(e) => halt("camera clock setup failed", e).await,
    };
    Timer::after(Duration::from_millis(20)).await;
    info!(
        "Camera bus, camera clock on ({} MHz on GPIO10):",
        CAMERA_XCLK.as_mhz()
    );
    let found = scan(&mut sccb);

    if found & (1 << i2c_addr::OV3660) != 0 {
        identify_16bit(&mut sccb, i2c_addr::OV3660);
    } else if found & (1 << OV2640_ADDR) != 0 {
        identify_ov2640(&mut sccb);
    } else {
        warn!("No camera found. Is the Sense board attached and its camera connector closed?");
    }

    info!("Done.");
    loop {
        Timer::after(Duration::from_secs(60)).await;
    }
}

/// Probes every 7-bit address with a 1-byte read, logs the devices that
/// acknowledge and returns them as a bit mask.
fn scan(i2c: &mut I2c<'_, Blocking>) -> u128 {
    let mut found: u128 = 0;
    for addr in 0x08u8..0x78 {
        let mut byte = [0u8; 1];
        match i2c.read(addr, &mut byte) {
            Ok(()) => found |= 1 << addr,
            Err(I2cError::AcknowledgeCheckFailed(AcknowledgeCheckFailedReason::Address)) => {}
            // The address was acknowledged, only the read was refused.
            Err(I2cError::AcknowledgeCheckFailed(_)) => found |= 1 << addr,
            Err(e) => {
                warn!("  0x{addr:02X}: {e:?}");
                // A bus error (no pull-ups, short) repeats for every address.
                if matches!(e, I2cError::Timeout | I2cError::ArbitrationLost) {
                    warn!("  bus error, scan aborted");
                    return found;
                }
            }
        }
    }
    for addr in (0x08u8..0x78).filter(|&a| found & (1 << a) != 0) {
        info!("  0x{addr:02X}: {}", device_name(addr));
    }
    info!("  {} device(s)", found.count_ones());
    found
}

fn device_name(addr: u8) -> &'static str {
    match addr {
        i2c_addr::OV3660 => "camera (OV3660 / OV5640)",
        OV2640_ADDR => "camera (OV2640)",
        _ => "unknown",
    }
}

/// Reads an 8-bit register at a 16-bit address. SCCB doesn't support a
/// repeated start, so the address write and the read are separate transfers.
fn read_reg16(i2c: &mut I2c<'_, Blocking>, addr: u8, reg: u16) -> Result<u8, I2cError> {
    i2c.write(addr, &reg.to_be_bytes())?;
    let mut value = [0u8; 1];
    i2c.read(addr, &mut value)?;
    Ok(value[0])
}

/// Identifies an OmniVision sensor with 16-bit registers (OV3660, OV5640):
/// chip ID at 0x300A/0x300B.
fn identify_16bit(i2c: &mut I2c<'_, Blocking>, addr: u8) {
    match (read_reg16(i2c, addr, 0x300A), read_reg16(i2c, addr, 0x300B)) {
        (Ok(hi), Ok(lo)) => {
            let pid = u16::from_be_bytes([hi, lo]);
            let name = match pid {
                0x3660 => "OV3660 (3 MP)",
                0x5640 => "OV5640 (5 MP)",
                _ => "unknown sensor",
            };
            info!("Camera chip ID 0x{pid:04X}: {name}");
        }
        (Err(e), _) | (_, Err(e)) => warn!("Reading the camera chip ID failed: {e:?}"),
    }
}

/// Reads an 8-bit register at an 8-bit address (OV2640), as two transfers.
fn read_reg8(i2c: &mut I2c<'_, Blocking>, addr: u8, reg: u8) -> Result<u8, I2cError> {
    i2c.write(addr, &[reg])?;
    let mut value = [0u8; 1];
    i2c.read(addr, &mut value)?;
    Ok(value[0])
}

/// Identifies an OV2640: select register bank 1 (0xFF = 1), chip ID at 0x0A/0x0B.
fn identify_ov2640(i2c: &mut I2c<'_, Blocking>) {
    let id = i2c.write(OV2640_ADDR, &[0xFF, 0x01]).and_then(|()| {
        Ok(u16::from_be_bytes([
            read_reg8(i2c, OV2640_ADDR, 0x0A)?,
            read_reg8(i2c, OV2640_ADDR, 0x0B)?,
        ]))
    });
    match id {
        Ok(pid) => info!(
            "Camera chip ID 0x{pid:04X}: {}",
            if pid >> 8 == 0x26 {
                "OV2640 (2 MP)"
            } else {
                "unknown sensor"
            }
        ),
        Err(e) => warn!("Reading the camera chip ID failed: {e:?}"),
    }
}
