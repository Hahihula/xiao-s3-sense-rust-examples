//! App-level helpers for the Seeed XIAO ESP32-S3 Sense, on top of the
//! `xiao-esp32s3-sense` board crate: a Wi-Fi station with reconnect, DHCP,
//! DNS and NTP ([`net`]), an HTTPS client with Mbed TLS on the chip's
//! accelerators and the Mozilla roots in flash ([`https`], [`ca_bundle`]),
//! minimal HTTP/1.1 ([`http`]), the Telegram Bot API ([`telegram`]), photos
//! on the microSD card ([`photos`], [`photo_store`]) and UTC dates ([`time`]).
//!
//! The hardware-independent modules ([`ca_bundle`] parsing, [`http`],
//! [`photos`], [`telegram`], [`time`]) also build for a PC, where they are
//! unit-tested: `cargo +stable test -p xiao-esp32s3-sense-app --target <host triple>`.
//!
//! Secrets are never logged: [`https::HttpsClient::request`] doesn't log the
//! request path (a bot token goes there) and [`net`] doesn't log the Wi-Fi
//! password.

#![no_std]
#![warn(missing_docs)]

extern crate alloc;

// Hardware-independent, tested on the host.
pub mod ca_bundle;
pub mod http;
pub mod photos;
pub mod telegram;
pub mod time;

// Board code.
#[cfg(target_arch = "xtensa")]
pub mod https;
#[cfg(target_arch = "xtensa")]
pub mod net;
#[cfg(target_arch = "xtensa")]
pub mod photo_store;
