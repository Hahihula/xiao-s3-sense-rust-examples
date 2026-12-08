//! Board support for the Seeed XIAO ESP32-S3 Sense: pin map, start-up, PSRAM,
//! the user LED, the BOOT button, the touch and temperature sensors, the PDM
//! microphone, the microSD slot and the OV3660 camera of the Sense expansion
//! board.
//!
//! Pin assignment follows the Seeed wiki and schematic:
//! <https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/>
//!
//! The drivers build only for the ESP32-S3. The hardware-independent modules
//! ([`jpeg`], [`jpeg_dc`], [`motion`], [`touch_filter`]) also build for a PC, where they are unit-tested:
//! `cargo +stable test -p xiao-esp32s3-sense --target <host triple>`.

#![no_std]

#[cfg(test)]
extern crate std;

// Hardware-independent, tested on the host.
pub mod jpeg;
pub mod jpeg_dc;
pub mod motion;
pub mod touch_filter;

// Drivers.
#[cfg(target_arch = "xtensa")]
pub mod board;
#[cfg(target_arch = "xtensa")]
pub mod button;
#[cfg(target_arch = "xtensa")]
pub mod camera;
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
