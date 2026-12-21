//! Helpers only the demos need: start-up and halting (`demo`), sound levels
//! (`level`) and randomness statistics (`stats`). The reusable app helpers
//! (Wi-Fi, NTP, HTTP, HTTPS, Telegram, photos on SD) are in the
//! `xiao-esp32s3-sense-app` library crate.
//!
//! `level` and `stats` are hardware-independent and also build for a PC,
//! where they are unit-tested: `cargo +stable test -p xiao-esp32s3-sense-examples --lib
//! --target <host triple>`.

#![no_std]

// Hardware-independent, tested on the host.
pub mod level;
pub mod stats;

// Board code.
#[cfg(target_arch = "xtensa")]
pub mod demo;
