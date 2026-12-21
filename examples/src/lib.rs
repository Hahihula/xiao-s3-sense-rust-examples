//! App-level helpers for the demos: start-up and halting (`demo`), Wi-Fi,
//! DHCP, DNS and NTP (`net`), minimal HTTP (`http`), UTC dates (`time`),
//! sound levels (`level`) and randomness statistics (`stats`). Kept out of the `xiao-esp32s3-sense`
//! library so a firmware using the board doesn't pull in what only the demos
//! need.
//!
//! `http`, `level`, `stats` and `time` are hardware-independent and also build for a
//! PC, where they are unit-tested: `cargo +stable test -p xiao-esp32s3-sense-examples --lib
//! --target <host triple>`.

#![no_std]

extern crate alloc;

// Hardware-independent, tested on the host.
pub mod ca_bundle;
pub mod http;
pub mod level;
pub mod photos;
pub mod stats;
pub mod telegram;
pub mod time;

// Board code.
#[cfg(target_arch = "xtensa")]
pub mod demo;
#[cfg(target_arch = "xtensa")]
pub mod https;
#[cfg(target_arch = "xtensa")]
pub mod net;
#[cfg(target_arch = "xtensa")]
pub mod photo_store;
