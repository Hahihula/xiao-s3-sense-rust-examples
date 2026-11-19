//! App-level helpers for the demos: start-up and halting (`demo`). Kept out
//! of the `xiao-esp32s3-sense` library so a firmware using the board doesn't
//! pull in what only the demos need.

#![no_std]

#[cfg(target_arch = "xtensa")]
pub mod demo;
