//! Board support for the Seeed XIAO ESP32-S3 Sense: pin map, start-up, PSRAM,
//! the user LED, and (in later releases) the BOOT button, the PDM microphone,
//! the OV3660 camera and the microSD slot of the Sense expansion board.
//!
//! Pin assignment follows the Seeed wiki and schematic:
//! <https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/>
//!
//! The drivers build only for the ESP32-S3. Hardware-independent modules,
//! once there are any, also build for a PC, where they are unit-tested:
//! `cargo +stable test -p xiao-esp32s3-sense --target <host triple>`.

#![no_std]

#[cfg(target_arch = "xtensa")]
pub mod board;
#[cfg(target_arch = "xtensa")]
pub mod button;
#[cfg(target_arch = "xtensa")]
pub mod led;
