//! Plumbing the demos share: start-up and halting.

use core::fmt::Debug;

use embassy_time::{Duration, Timer};
use log::error;

/// Starts a demo: HAL at full clock, logger, internal heap (the RAM the
/// bootloader used, plus `extra_heap` bytes if given), esp-rtos on TIMG0,
/// then waits for the USB console and logs the title. Binds the
/// peripherals to `$p`.
///
/// ```ignore
/// xiao_esp32s3_sense_examples::start!(p, "Demo 01: LED and button");
/// xiao_esp32s3_sense_examples::start!(p, "Demo 06: Wi-Fi", extra_heap = 64 * 1024);
/// ```
#[macro_export]
macro_rules! start {
    ($p:ident, $title:expr $(, extra_heap = $extra:expr)?) => {
        let $p = xiao_esp32s3_sense::board::init();
        xiao_esp32s3_sense::board::init_logger();
        esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: xiao_esp32s3_sense::board::RECLAIMED_HEAP);
        $( esp_alloc::heap_allocator!(size: $extra); )?
        let timg0 = esp_hal::timer::timg::TimerGroup::new($p.TIMG0);
        esp_rtos::start(timg0.timer0, $p.FROM_CPU_INTR0);
        xiao_esp32s3_sense::board::wait_for_console().await;
        log::info!("=== {} ===", $title);
    };
}

/// Logs what failed and stops here (the executor keeps running other tasks).
pub async fn halt(what: &str, e: impl Debug) -> ! {
    error!("{what}: {e:?}");
    loop {
        Timer::after(Duration::from_secs(1)).await;
    }
}
