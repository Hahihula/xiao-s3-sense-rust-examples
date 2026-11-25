//! Demo 11: deep sleep with timer and button wake-up, logged to the SD card.
//!
//! Every wake-up resets the chip. The demo then counts the boot in RTC fast
//! memory (which stays powered in deep sleep), finds out what woke it (cold
//! boot, the timer or the BOOT button), appends a line to `SLEEPLOG.TXT` on
//! the microSD card, stays awake for 5 seconds and goes back to deep sleep
//! for 20 seconds. Pressing BOOT wakes it early.
//!
//! The USB console disappears during deep sleep and comes back after each
//! wake-up, so the log on the card is the record of the night. To flash a
//! new demo while the board sleeps, hold BOOT and press RESET.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

extern crate alloc;

use alloc::{format, string::String};

use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};
use esp_backtrace as _;
use esp_hal::{
    gpio::{Event, Input, InputConfig, Pull, WakeupConfig},
    rtc_cntl::{
        SocResetReason, WakeupSource, reset_reason,
        sleep::{LowPower, RtcSleepConfig},
        wakeup_cause,
    },
    system::Cpu,
    time::Duration as HalDuration,
};
use log::{info, warn};
use xiao_esp32s3_sense::sdcard::{
    MAX_CLOCK, SdCard,
    embedded_sdmmc::{Mode, TimeSource, Timestamp, VolumeIdx, VolumeManager},
};

esp_bootloader_esp_idf::esp_app_desc!();

const LOG_FILE: &str = "SLEEPLOG.TXT";
/// How long the board stays awake after each wake-up.
const AWAKE: embassy_time::Duration = embassy_time::Duration::from_secs(5);
/// How long it sleeps unless BOOT wakes it.
const SLEEP: HalDuration = HalDuration::from_secs(20);

/// Boots since power-on. In RTC fast memory, which keeps its contents in
/// deep sleep; zeroed on the first boot after power-on.
#[esp_hal::ram(unstable(rtc_fast, persistent))]
static mut BOOTS: u32 = 0;
/// Milliseconds spent awake since power-on, kept the same way.
#[esp_hal::ram(unstable(rtc_fast, persistent))]
static mut AWAKE_MS: u32 = 0;

/// The board has no battery-backed clock, so files get this timestamp.
struct FixedTime;

impl TimeSource for FixedTime {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 56,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 0,
            minutes: 0,
            seconds: 0,
        }
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    xiao_esp32s3_sense_examples::start!(p, "Demo 11: deep sleep");

    // The persistent statics are only touched here, before anything else runs.
    // SAFETY: single-threaded access at start-up.
    let (boot, awake_before) = unsafe {
        let power_on = reset_reason(Cpu::ProCpu) != Some(SocResetReason::CoreDeepSleep);
        if power_on {
            BOOTS = 0;
            AWAKE_MS = 0;
        }
        BOOTS = BOOTS.wrapping_add(1);
        (BOOTS, AWAKE_MS)
    };

    let causes = wakeup_cause();
    let cause = if causes.is_empty() {
        "power-on or reset"
    } else if causes.contains(WakeupSource::Timer) {
        "timer"
    } else if causes.contains(WakeupSource::Ext0)
        || causes.contains(WakeupSource::Ext1)
        || causes.contains(WakeupSource::Gpio)
    {
        "BOOT button"
    } else {
        "other"
    };
    let line = format!(
        "boot {boot}: woken by {cause}, awake {} s in total before this boot\n",
        awake_before / 1000
    );
    info!("{}", line.trim_end());
    info!(
        "reset reason {:?}, wake-up sources {causes:?}",
        reset_reason(Cpu::ProCpu)
    );

    match append_log(p.SPI2, p.GPIO7, p.GPIO8, p.GPIO9, p.GPIO21, &line) {
        Ok(lines) => info!("Appended to {LOG_FILE} on the SD card ({lines} lines now)"),
        Err(e) => warn!("SD log: {e}"),
    }

    info!(
        "Awake for {} s, then deep sleep for {} s (BOOT wakes earlier)",
        AWAKE.as_secs(),
        SLEEP.as_secs()
    );
    Timer::after(AWAKE).await;

    // BOOT (GPIO0) wakes the chip on a low level through the low-power path,
    // which works in deep sleep. The pull-up stays on during the sleep.
    let mut boot_button = Input::new(p.GPIO0, InputConfig::default().with_pull(Pull::Up));
    boot_button.listen(Event::LowLevel);
    if let Err(e) =
        boot_button.apply_wakeup_config(&WakeupConfig::default().with_low_power_path(true))
    {
        warn!("BOOT can't wake the chip: {e:?}");
    }

    let mut low_power = LowPower::new(p.LPWR);
    low_power.set_wakeup_deadline(esp_hal::time::Instant::now() + SLEEP);

    // SAFETY: as above; nothing else uses the statics.
    unsafe {
        AWAKE_MS = AWAKE_MS.wrapping_add(Instant::now().as_millis() as u32);
    }
    info!("Sleeping. Good night.");
    Timer::after_millis(50).await; // let the log line out

    let mut config = RtcSleepConfig::deep();
    // Keep RTC fast memory powered, so BOOTS and AWAKE_MS survive.
    config.set_rtc_fastmem_pd_en(false);
    low_power.sleep_deep(config)
}

/// Appends `line` to the log file and returns how many lines it has now.
#[allow(
    clippy::large_stack_frames,
    reason = "the file system's block transfers are inlined here; called once from main"
)]
fn append_log(
    spi: esp_hal::peripherals::SPI2<'_>,
    sck: esp_hal::peripherals::GPIO7<'_>,
    miso: esp_hal::peripherals::GPIO8<'_>,
    mosi: esp_hal::peripherals::GPIO9<'_>,
    cs: esp_hal::peripherals::GPIO21<'_>,
    line: &str,
) -> Result<usize, String> {
    let card = SdCard::new(spi, sck, miso, mosi, cs).map_err(|e| format!("{e:?}"))?;
    if card.card_type().is_none() {
        return Err("no card in the slot".into());
    }
    let _ = card.set_clock(MAX_CLOCK);
    let fs = VolumeManager::new(card, FixedTime);
    let err = |e| format!("{e:?}");
    let volume = fs.open_volume(VolumeIdx(0)).map_err(err)?;
    let root = volume.open_root_dir().map_err(err)?;

    let file = root
        .open_file_in_dir(LOG_FILE, Mode::ReadWriteCreateOrAppend)
        .map_err(err)?;
    file.write(line.as_bytes()).map_err(err)?;
    file.close().map_err(err)?;

    let file = root
        .open_file_in_dir(LOG_FILE, Mode::ReadOnly)
        .map_err(err)?;
    let mut lines = 0;
    let mut buf = [0u8; 256];
    while !file.is_eof() {
        let n = file.read(&mut buf).map_err(err)?;
        lines += buf[..n].iter().filter(|&&b| b == b'\n').count();
    }
    Ok(lines)
}
