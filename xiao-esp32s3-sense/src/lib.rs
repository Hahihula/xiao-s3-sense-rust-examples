//! Board support for the Seeed XIAO ESP32-S3 Sense: pin map, start-up, PSRAM,
//! the user LED, the BOOT button, the touch and temperature sensors, the PDM
//! microphone and the microSD slot of the Sense expansion board, and (in a
//! later release) the OV3660 camera.
//!
//! Pin assignment follows the Seeed wiki and schematic:
//! <https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/>
//!
//! The drivers build only for the ESP32-S3. The hardware-independent modules
//! ([`touch_filter`]) also build for a PC, where they are unit-tested:
//! `cargo +stable test -p xiao-esp32s3-sense --target <host triple>`.

#![no_std]

// Hardware-independent, tested on the host.
pub mod touch_filter;

// Drivers.
#[cfg(target_arch = "xtensa")]
pub mod board;
#[cfg(target_arch = "xtensa")]
pub mod button;
#[cfg(target_arch = "xtensa")]
pub mod led;
#[cfg(target_arch = "xtensa")]
pub mod microphone;
#[cfg(target_arch = "xtensa")]
pub mod sdcard;
#[cfg(target_arch = "xtensa")]
pub mod temperature;
#[cfg(target_arch = "xtensa")]
pub mod touch;
