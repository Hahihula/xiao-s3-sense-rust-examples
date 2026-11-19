//! Demo 06: Wi-Fi station, DHCP, DNS, NTP and a web page.
//!
//! Scans for access points, connects to the network given at build time in
//! `WIFI_SSID` / `WIFI_PASSWORD`, gets an address over DHCP, resolves a host
//! name and fetches the time over NTP. Then it serves a web page on port 80:
//! a button switches the user LED, and the page shows the UTC time, uptime,
//! signal strength and free heap. Reconnects automatically if the link drops.
//!
//! ```text
//! WIFI_SSID='my network' WIFI_PASSWORD='secret' cargo run --release --bin 06_wifi
//! ```
//!
//! HTTP API: `GET /` is the page, `GET /api/status` returns the state as
//! JSON, `GET /api/led?on=1` (or `0`) switches the LED first.
//!
//! The U.FL antenna that comes with the board must be attached.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use core::{
    cell::Cell,
    sync::atomic::{AtomicBool, Ordering},
};

use embassy_executor::Spawner;
use embassy_net::{
    Stack,
    tcp::{Error as TcpError, TcpSocket},
};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
    signal::Signal,
};
use embassy_time::{Duration, Instant, Timer};
use embedded_io_async::Write;
use esp_backtrace as _;
use esp_radio::wifi::{
    WifiController,
    scan::{ScanConfig, ScanTypeConfig},
};
use log::{error, info, warn};
use xiao_esp32s3_sense::board::UserLed;
use xiao_esp32s3_sense_examples::{
    http,
    net::{self, Clock, NTP_SERVER},
};

esp_bootloader_esp_idf::esp_app_desc!();

const PAGE: &str = include_str!("../../assets/wifi_led.html");
const DNS_TEST_HOST: &str = "wiki.seeedstudio.com";
/// Server tasks, so a browser's second connection isn't blocked.
const SERVERS: usize = 2;
/// A client that sends nothing for this long is dropped.
const CLIENT_TIMEOUT: Duration = Duration::from_secs(10);

/// LED state as set from the web page.
static LED_ON: AtomicBool = AtomicBool::new(false);
/// Wakes the LED task with a new state.
static LED_UPDATE: Signal<CriticalSectionRawMutex, bool> = Signal::new();
/// Wall clock, once NTP has answered.
static CLOCK: Mutex<CriticalSectionRawMutex, Cell<Option<Clock>>> = Mutex::new(Cell::new(None));

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // The Wi-Fi driver needs about 60 KiB more internal RAM.
    xiao_esp32s3_sense_examples::start!(
        p,
        "Demo 06: Wi-Fi, DHCP, DNS, NTP, web page",
        extra_heap = 96 * 1024
    );

    spawner.spawn(led_task(UserLed::new(p.GPIO21)).expect("spawn LED task"));

    let Some((ssid, password)) = net::credentials() else {
        // Without credentials only the scan is useful.
        let (mut controller, _interface) = net::init_wifi(p.WIFI, None).expect("Wi-Fi init");
        scan(&mut controller, None).await;
        error!("WIFI_SSID was not set at build time; rebuild with:");
        error!("  WIFI_SSID=<name> WIFI_PASSWORD=<password> cargo run --release --bin 06_wifi");
        loop {
            Timer::after(Duration::from_secs(60)).await;
        }
    };

    let config = net::station_config(ssid, password).expect("SSID or password too long");
    let (mut controller, interface) = net::init_wifi(p.WIFI, Some(config)).expect("Wi-Fi init");
    info!(
        "Station configured for '{ssid}' ({})",
        if password.is_empty() {
            "open"
        } else {
            "WPA2-Personal"
        }
    );
    scan(&mut controller, Some(ssid)).await;

    let stack = net::start_wifi(&spawner, controller, interface);
    info!("Waiting for DHCP...");
    stack.wait_config_up().await;
    net::print_config(stack);
    net::check_dns(stack, DNS_TEST_HOST).await;

    for _ in 0..SERVERS {
        spawner.spawn(web_task(stack).expect("spawn web task"));
    }
    if let Some(config) = stack.config_v4() {
        info!("Open http://{}/ in a browser", config.address.address());
    }

    // Sync the clock (retried until it works), then log the time every minute.
    loop {
        if CLOCK.lock(Cell::get).is_none() {
            match Clock::sync(stack, NTP_SERVER).await {
                Ok(clock) => {
                    info!("NTP: {} UTC", clock.now());
                    CLOCK.lock(|c| c.set(Some(clock)));
                }
                Err(e) => warn!("NTP query to {NTP_SERVER} failed: {e}"),
            }
        }
        Timer::after(Duration::from_secs(60)).await;
        if let Some(clock) = CLOCK.lock(Cell::get) {
            info!(
                "{} UTC | RSSI {} dBm | free heap {} KiB",
                clock.now(),
                net::rssi().unwrap_or(0),
                esp_alloc::HEAP.free() / 1024
            );
        }
    }
}

/// Lists nearby access points and warns when `wanted` is not among them.
#[allow(
    clippy::large_stack_frames,
    reason = "the esp-radio scan future is ~1 KiB; awaited once from main"
)]
async fn scan(controller: &mut WifiController<'_>, wanted: Option<&str>) {
    info!("Scanning...");
    match controller
        .scan_async(
            // The default listens only 10-20 ms per channel and misses
            // access points; ESP-IDF uses up to 120 ms.
            &ScanConfig::default()
                .with_max(15)
                .with_scan_type(ScanTypeConfig::Active {
                    min: esp_hal::time::Duration::from_millis(50),
                    max: esp_hal::time::Duration::from_millis(150),
                }),
        )
        .await
    {
        Ok(aps) => {
            info!("Found {} access point(s):", aps.len());
            for ap in &aps {
                info!(
                    "  {:>4} dBm  ch {:>2}  {:<32} {:?}",
                    ap.signal_strength,
                    ap.channel,
                    ap.ssid.as_str(),
                    ap.auth_method
                );
            }
            if let Some(wanted) = wanted
                && !aps.iter().any(|ap| ap.ssid.as_str() == wanted)
            {
                warn!(
                    "'{wanted}' was not found in the scan (SSIDs are case-sensitive, 2.4 GHz only)"
                );
            }
        }
        Err(e) => warn!("scan failed: {e:?}"),
    }
}

#[embassy_executor::task]
async fn led_task(mut led: UserLed<'static>) {
    loop {
        led.set(LED_UPDATE.wait().await);
    }
}

/// Accepts connections on port 80 and answers them, one at a time.
#[allow(
    clippy::large_stack_frames,
    reason = "the socket buffers live in the task's future, which embassy keeps in a static pool"
)]
#[embassy_executor::task(pool_size = SERVERS)]
async fn web_task(stack: Stack<'static>) -> ! {
    let mut rx = [0u8; 1024];
    let mut tx = [0u8; 2048];
    loop {
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
        socket.set_timeout(Some(CLIENT_TIMEOUT));
        if let Err(e) = socket.accept(80).await {
            warn!("accept failed: {e:?}");
            continue;
        }
        if let Err(e) = handle(&mut socket).await {
            warn!("connection error: {e:?}");
        }
        // Send what is left, then close.
        socket.close();
        let _ = socket.flush().await;
    }
}

/// Reads one request and writes the response.
#[allow(
    clippy::large_stack_frames,
    reason = "awaited inside `web_task`, so the request buffer is part of its static future"
)]
async fn handle(socket: &mut TcpSocket<'_>) -> Result<(), TcpError> {
    let mut head = [0u8; 1024];
    let mut len = 0;
    while len < head.len() && !http::header_complete(&head[..len]) {
        match socket.read(&mut head[len..]).await? {
            0 => return Ok(()), // closed before a full request
            n => len += n,
        }
    }

    let Some(request) = http::parse_request(&head[..len]) else {
        return respond(socket, "400 Bad Request", "text/plain", b"bad request").await;
    };
    match (request.method, request.path) {
        ("GET", "/") => {
            respond(
                socket,
                "200 OK",
                "text/html; charset=utf-8",
                PAGE.as_bytes(),
            )
            .await
        }
        ("GET", "/api/status") => status(socket).await,
        ("GET", "/api/led") => {
            match http::query_param(request.query, "on") {
                Some("1") => set_led(true),
                Some("0") => set_led(false),
                _ => {
                    return respond(socket, "400 Bad Request", "text/plain", b"on=0 or on=1").await;
                }
            }
            status(socket).await
        }
        _ => respond(socket, "404 Not Found", "text/plain", b"not found").await,
    }
}

fn set_led(on: bool) {
    if LED_ON.swap(on, Ordering::Relaxed) != on {
        info!("web: LED {}", if on { "on" } else { "off" });
        LED_UPDATE.signal(on);
    }
}

/// Answers with the state as JSON.
async fn status(socket: &mut TcpSocket<'_>) -> Result<(), TcpError> {
    let mut time = [0u8; 24];
    let time = match CLOCK.lock(Cell::get) {
        Some(clock) => http::format(&mut time, format_args!("{}", clock.now())),
        None => None,
    }
    .and_then(|t| core::str::from_utf8(t).ok())
    .unwrap_or("");

    let mut json = [0u8; 160];
    let body = http::format(
        &mut json,
        format_args!(
            "{{\"led\":{},\"time\":\"{time}\",\"uptime\":{},\"rssi\":{},\"heap\":{}}}",
            LED_ON.load(Ordering::Relaxed),
            Instant::now().as_secs(),
            net::rssi().unwrap_or(0),
            esp_alloc::HEAP.free()
        ),
    )
    .unwrap_or(b"{}");
    respond(socket, "200 OK", "application/json", body).await
}

async fn respond(
    socket: &mut TcpSocket<'_>,
    status: &str,
    content_type: &str,
    body: &[u8],
) -> Result<(), TcpError> {
    let mut buf = [0u8; 192];
    let header = http::response_header(&mut buf, status, content_type, body.len())
        .expect("192 bytes hold any header written here");
    socket.write_all(header).await?;
    socket.write_all(body).await
}
