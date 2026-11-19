//! Demo 00: board bring-up.
//!
//! Prints chip and memory information from eFuse, tests the 8 MB octal PSRAM
//! and maps it into the heap, then blinks the orange user LED (GPIO21) once
//! per second.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

extern crate alloc;

use alloc::vec::Vec;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_backtrace as _;
use esp_hal::{
    efuse::{self, InterfaceMacAddress},
    psram::Psram,
};
use log::{info, warn};
use xiao_esp32s3_sense::board::{self, UserLed};

esp_bootloader_esp_idf::esp_app_desc!();

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    xiao_esp32s3_sense_examples::start!(peripherals, "XIAO ESP32-S3 Sense bring-up");

    let mut led = UserLed::new(peripherals.GPIO21);
    led.set(true);

    print_chip_info();

    let psram = board::psram(peripherals.PSRAM);
    test_psram(&psram);
    esp_alloc::psram_allocator!(&psram);
    check_heap();

    info!("Bring-up done. The orange user LED blinks once per second.");
    let mut seconds = 0u32;
    loop {
        led.set(true);
        Timer::after(Duration::from_millis(500)).await;
        led.set(false);
        Timer::after(Duration::from_millis(500)).await;
        seconds += 1;
        if seconds.is_multiple_of(10) {
            info!("alive, uptime {} s", Instant::now().as_secs());
        }
    }
}

fn print_chip_info() {
    let rev = efuse::chip_revision();
    info!("Chip revision: v{}.{}", rev.major, rev.minor);
    info!(
        "Wi-Fi STA MAC: {}",
        efuse::interface_mac_address(InterfaceMacAddress::Station)
    );
    info!(
        "BT MAC:        {}",
        efuse::interface_mac_address(InterfaceMacAddress::Bluetooth)
    );

    // ESP32-S3R8: no flash in the package (capacity code 0, the 8 MB flash is
    // a separate chip), 8 MB octal PSRAM in the package.
    let psram_cap = efuse::read_field_le::<u8>(efuse::PSRAM_CAP)
        | (u8::from(efuse::read_bit(efuse::PSRAM_CAP_3)) << 2);
    let psram_vendor = efuse::read_field_le::<u8>(efuse::PSRAM_VENDOR);
    info!(
        "eFuse: package {}, in-package PSRAM capacity code {psram_cap}, PSRAM vendor {psram_vendor}, \
         in-package flash capacity code {}, octal flash {}",
        efuse::read_field_le::<u8>(efuse::PKG_VERSION),
        efuse::read_field_le::<u8>(efuse::FLASH_CAP),
        efuse::read_bit(efuse::FLASH_TYPE),
    );
}

/// Writes an address-derived pattern over the whole PSRAM and reads it back.
fn test_psram(psram: &Psram) {
    let (start, size) = psram.raw_parts();
    info!("PSRAM: {} KiB mapped at {:p}", size / 1024, start);
    if size == 0 {
        warn!("PSRAM not detected");
        return;
    }

    let words = size / 4;
    let base = start.cast::<u32>();
    let pattern = |i: usize| (i as u32).wrapping_mul(0x9E37_79B9) ^ 0xA5A5_5A5A;

    let t0 = Instant::now();
    for i in 0..words {
        // SAFETY: `i` stays inside the mapped PSRAM region, which nothing else uses yet.
        unsafe { base.add(i).write_volatile(pattern(i)) };
    }
    let write_ms = t0.elapsed().as_millis();

    let t0 = Instant::now();
    let errors = (0..words)
        // SAFETY: as above.
        .filter(|&i| unsafe { base.add(i).read_volatile() } != pattern(i))
        .count();
    let read_ms = t0.elapsed().as_millis();

    let mib = size as u64 / (1024 * 1024);
    info!(
        "PSRAM test: {errors} bad words, write {write_ms} ms (~{} MiB/s), read {read_ms} ms (~{} MiB/s)",
        mib * 1000 / write_ms.max(1),
        mib * 1000 / read_ms.max(1),
    );
}

fn check_heap() {
    let buf: Vec<u8> = alloc::vec![0x5A; 1024 * 1024];
    let ok = buf.iter().all(|&b| b == 0x5A);
    info!(
        "Heap: 1 MiB allocation at {:p} {}",
        buf.as_ptr(),
        if ok { "OK" } else { "CORRUPT" }
    );
    drop(buf);
    info!("{}", esp_alloc::HEAP.stats());
}
