//! App-level helpers for the demos: start-up and halting (`demo`), and
//! randomness statistics (`stats`). Kept out of the `xiao-esp32s3-sense`
//! library so a firmware using the board doesn't pull in what only the demos
//! need.
//!
//! `stats` is hardware-independent and also builds for a PC, where it is
//! unit-tested: `cargo +stable test -p xiao-esp32s3-sense-examples --lib
//! --target <host triple>`.

#![no_std]

// Hardware-independent, tested on the host.
pub mod stats;

// Board code.
#[cfg(target_arch = "xtensa")]
pub mod demo;
