//! Network setup shared by the demos: a Wi-Fi station with an embassy-net
//! stack running DHCP, plus DNS/NTP helpers. Ported from the
//! ESP32-S31-Function-CoreBoard-1 examples.
//!
//! Wi-Fi credentials are read at build time from the `WIFI_SSID` and
//! `WIFI_PASSWORD` environment variables. An empty or missing password
//! selects an open network.

use core::{
    net::{IpAddr, SocketAddr},
    sync::atomic::{AtomicI32, Ordering},
};

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};

use embassy_net::{
    Config as NetConfig, IpAddress, Runner, Stack, StackResources,
    dns::DnsQueryType,
    udp::{PacketMetadata, UdpSocket},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_hal::{peripherals::WIFI, rng::Rng};
use esp_radio::wifi::{
    AuthenticationMethodConfig, Config as WifiConfig, ControllerConfig, Interface, WifiController,
    WifiError,
    sta::{ScanMethod, StationConfig},
};
use log::{info, warn};
use sntpc::NtpContext;
use sntpc_net_embassy::UdpSocketWrapper;
use sntpc_time_embassy::EmbassyTimestampGenerator;
use static_cell::StaticCell;

/// Socket slots: DHCP, DNS, plus a few for the application.
const SOCKETS: usize = 6;
const RECONNECT_DELAY: Duration = Duration::from_secs(5);
/// A connect attempt normally finishes within a few seconds; give up after this.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(30);
/// The stack notices a lost link right away; don't wait for it longer than this.
const LINK_DOWN_TIMEOUT: Duration = Duration::from_secs(5);

/// How often the connection task refreshes [`rssi`].
const RSSI_PERIOD: Duration = Duration::from_secs(5);
/// Latest signal strength in dBm, 0 while not connected.
static RSSI: AtomicI32 = AtomicI32::new(0);

/// Signal strength of the Wi-Fi link in dBm (refreshed every 5 s), or `None`
/// while not connected.
#[must_use]
pub fn rssi() -> Option<i32> {
    Some(RSSI.load(Ordering::Relaxed)).filter(|&r| r != 0)
}

/// Build-time Wi-Fi credentials, if `WIFI_SSID` was set.
pub fn credentials() -> Option<(&'static str, &'static str)> {
    let ssid = option_env!("WIFI_SSID").filter(|s| !s.is_empty())?;
    Some((ssid, option_env!("WIFI_PASSWORD").unwrap_or("")))
}

/// Station configuration for `ssid`; an empty `password` selects an open network.
pub fn station_config(ssid: &str, password: &str) -> Result<WifiConfig, WifiError> {
    let auth = if password.is_empty() {
        AuthenticationMethodConfig::Open
    } else {
        AuthenticationMethodConfig::Wpa2Personal(
            password
                .try_into()
                .map_err(|_| WifiError::InvalidArguments)?,
        )
    };
    // Scan all channels before joining, so the strongest access point of
    // the network is chosen (the default fast scan takes the first one found).
    let station = StationConfig::default()
        .with_ssid(ssid.try_into().map_err(|_| WifiError::InvalidArguments)?)
        .with_authentication(auth)
        .with_scan_method(ScanMethod::AllChannels);
    Ok(WifiConfig::Station(station))
}

/// Creates the station interface and starts the Wi-Fi controller with `config`
/// (or an unconfigured station when `None`), following the esp-radio examples.
pub fn init_wifi(
    wifi: WIFI<'static>,
    config: Option<WifiConfig>,
) -> Result<(WifiController<'static>, Interface), WifiError> {
    let interface = Interface::station();
    let controller = new_controller(wifi, config)?;
    Ok((controller, interface))
}

/// Powers the radio up and starts the Wi-Fi driver. Dropping the controller
/// stops the driver, frees its memory and powers the radio down again.
fn new_controller(
    wifi: WIFI<'_>,
    config: Option<WifiConfig>,
) -> Result<WifiController<'_>, WifiError> {
    let controller_config = match config {
        Some(config) => ControllerConfig::default().with_initial_config(config),
        None => ControllerConfig::default(),
    };
    WifiController::new(wifi, controller_config)
}

/// A random seed for the network stack.
fn seed() -> u64 {
    let rng = Rng::new();
    (u64::from(rng.random()) << 32) | u64::from(rng.random())
}

/// Starts a network stack with DHCP on the Wi-Fi station and spawns the
/// runner and the connect/reconnect tasks.
pub fn start_wifi(
    spawner: &Spawner,
    controller: WifiController<'static>,
    interface: Interface,
) -> Stack<'static> {
    let stack = start_stack(spawner, interface);
    spawner.spawn(connection_task(controller).expect("spawn wifi task"));
    stack
}

/// Creates the network stack with DHCP on `interface` and spawns its runner.
fn start_stack(spawner: &Spawner, interface: Interface) -> Stack<'static> {
    static RESOURCES: StaticCell<StackResources<SOCKETS>> = StaticCell::new();

    let (stack, runner) = embassy_net::new(
        interface,
        NetConfig::dhcpv4(Default::default()),
        RESOURCES.init(StackResources::new()),
        seed(),
    );

    spawner.spawn(wifi_net_task(runner).expect("spawn net task"));
    stack
}

/// Connects to the network from `WIFI_SSID` / `WIFI_PASSWORD` and starts
/// its stack (see [`start_wifi`]). `None`, with a log line, if no SSID was
/// set at build time or the radio fails to start.
pub fn start_wifi_from_env(spawner: &Spawner, wifi: WIFI<'static>) -> Option<Stack<'static>> {
    let Some((ssid, password)) = credentials() else {
        info!("WIFI_SSID not set at build time, Wi-Fi stays off");
        return None;
    };
    let started = station_config(ssid, password).and_then(|config| init_wifi(wifi, Some(config)));
    match started {
        Ok((controller, interface)) => Some(start_wifi(spawner, controller, interface)),
        Err(e) => {
            warn!("Wi-Fi start failed: {e:?}");
            None
        }
    }
}

/// Like [`start_wifi_from_env`], with a [`RadioSwitch`] to power the radio
/// down and up again while the program runs.
pub fn start_switchable_wifi_from_env(
    spawner: &Spawner,
    wifi: WIFI<'static>,
) -> Option<(Stack<'static>, RadioSwitch)> {
    let Some((ssid, password)) = credentials() else {
        info!("WIFI_SSID not set at build time, Wi-Fi stays off");
        return None;
    };
    let started = station_config(ssid, password)
        .and_then(|config| start_switchable_wifi(spawner, wifi, config));
    match started {
        Ok(started) => Some(started),
        Err(e) => {
            warn!("Wi-Fi start failed: {e:?}");
            None
        }
    }
}

/// Connects with `config` (see [`station_config`]) and starts the network
/// stack, with a [`RadioSwitch`] to power the radio down and up again. For
/// credentials that are only known at run time. Call at most once.
///
/// # Errors
///
/// If the Wi-Fi driver doesn't start.
pub fn start_switchable_wifi(
    spawner: &Spawner,
    wifi: WIFI<'static>,
    config: WifiConfig,
) -> Result<(Stack<'static>, RadioSwitch), WifiError> {
    // SAFETY: the clone goes into the first controller. `switchable_task`
    // drops that controller before it uses `wifi` for the next one.
    let first = unsafe { wifi.clone_unchecked() };
    let (controller, interface) = init_wifi(first, Some(config.clone()))?;
    let stack = start_stack(spawner, interface);
    spawner.spawn(switchable_task(wifi, config, controller).expect("spawn wifi task"));
    Ok((stack, RadioSwitch { stack }))
}

/// `true`: radio on, `false`: off. See [`RadioSwitch`].
static RADIO_REQUEST: Signal<CriticalSectionRawMutex, bool> = Signal::new();
/// The radio has been powered down.
static RADIO_IS_OFF: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Powers the Wi-Fi radio down and up; see [`start_switchable_wifi_from_env`].
/// The network stack stays: it only sees its link go down and come back.
pub struct RadioSwitch {
    stack: Stack<'static>,
}

impl RadioSwitch {
    /// Leaves the network, stops the Wi-Fi driver (which frees its memory)
    /// and powers the radio down. Returns when that is done. Close all
    /// connections first.
    pub async fn off(&mut self) {
        RADIO_IS_OFF.reset();
        RADIO_REQUEST.signal(false);
        RADIO_IS_OFF.wait().await;
        // So a `wait_config_up` after `on` waits for the new link instead of
        // seeing the old one's address.
        if with_timeout(LINK_DOWN_TIMEOUT, self.stack.wait_config_down())
            .await
            .is_err()
        {
            warn!("the network stack didn't notice that the radio is off");
        }
    }

    /// Powers the radio up and connects in the background, retrying until it
    /// works. Wait for the network with [`Stack::wait_config_up`].
    pub fn on(&mut self) {
        RADIO_REQUEST.signal(true);
    }
}

/// Waits until [`RadioSwitch`] asks for `on`.
async fn radio_request(on: bool) {
    while RADIO_REQUEST.wait().await != on {}
}

/// Keeps the station connected while the radio is switched on.
#[embassy_executor::task]
async fn switchable_task(
    mut wifi: WIFI<'static>,
    config: WifiConfig,
    first: WifiController<'static>,
) -> ! {
    let mut first = Some(first);
    loop {
        let started = match first.take() {
            Some(controller) => Ok(controller),
            None => new_controller(wifi.reborrow(), Some(config.clone())),
        };
        match started {
            Ok(mut controller) => {
                select(keep_connected(&mut controller), radio_request(false)).await;
                RSSI.store(0, Ordering::Relaxed);
                // An error only means that it wasn't connected.
                let _ = with_timeout(RECONNECT_DELAY, controller.disconnect_async()).await;
                drop(controller);
                info!("Wi-Fi radio off");
            }
            Err(e) => {
                warn!("Wi-Fi start failed: {e:?}, retrying in 5 s");
                if with_timeout(RECONNECT_DELAY, radio_request(false))
                    .await
                    .is_err()
                {
                    continue;
                }
            }
        }
        RADIO_IS_OFF.signal(());
        radio_request(true).await;
        info!("Wi-Fi radio on");
    }
}

#[embassy_executor::task]
async fn wifi_net_task(mut runner: Runner<'static, Interface>) -> ! {
    runner.run().await
}

/// Logs the address, gateway and DNS servers DHCP handed out.
pub fn print_config(stack: Stack<'_>) {
    if let Some(config) = stack.config_v4() {
        info!(
            "DHCP: address {}, gateway {:?}, DNS {:?}",
            config.address, config.gateway, config.dns_servers
        );
    }
}

/// Wall-clock time from one NTP query plus the uptime since.
#[derive(Debug, Clone, Copy)]
pub struct Clock {
    unix: u64,
    synced_at: Instant,
}

impl Clock {
    /// Queries `server` and starts the clock from its answer.
    ///
    /// # Errors
    ///
    /// See [`ntp_time`].
    pub async fn sync(stack: Stack<'_>, server: &str) -> Result<Self, NtpError> {
        let unix = ntp_time(stack, server).await?;
        Ok(Self {
            unix,
            synced_at: Instant::now(),
        })
    }

    /// Current Unix time in seconds.
    #[must_use]
    pub fn unix(&self) -> u64 {
        self.unix + self.synced_at.elapsed().as_secs()
    }

    /// Current UTC date and time.
    #[must_use]
    pub fn now(&self) -> DateTime {
        DateTime::from_unix(self.unix())
    }
}

/// NTP server the demos use.
pub const NTP_SERVER: &str = "pool.ntp.org";

/// Every 10 s logs the UTC time and the IP address, forever. Syncs the clock
/// over NTP first (retried every round until it works) and waits for DHCP
/// again whenever the network goes down.
pub async fn log_time_forever(stack: Stack<'_>) -> ! {
    let mut clock = None;
    loop {
        if clock.is_none() {
            match Clock::sync(stack, NTP_SERVER).await {
                Ok(c) => {
                    info!("NTP: {} ({})", c.now(), c.unix());
                    clock = Some(c);
                }
                Err(e) => warn!("NTP query to {NTP_SERVER} failed: {e}"),
            }
        }

        Timer::after(Duration::from_secs(10)).await;

        if !stack.is_config_up() {
            warn!("network down, waiting for DHCP...");
            stack.wait_config_up().await;
            print_config(stack);
        }
        if let Some(clock) = clock {
            match stack.config_v4() {
                Some(config) => info!("{} | IP {}", clock.now(), config.address),
                None => info!("{} | no IP", clock.now()),
            }
        }
    }
}

/// Resolves `host` and logs the result; for checking DNS works.
pub async fn check_dns(stack: Stack<'_>, host: &str) {
    match stack.dns_query(host, DnsQueryType::A).await {
        Ok(addrs) => info!("DNS: {host} -> {addrs:?}"),
        Err(e) => warn!("DNS lookup of {host} failed: {e:?}"),
    }
}

#[embassy_executor::task]
async fn connection_task(mut controller: WifiController<'static>) -> ! {
    keep_connected(&mut controller).await
}

/// Connects, and reconnects whenever the link drops, forever.
async fn keep_connected(controller: &mut WifiController<'_>) -> ! {
    loop {
        if controller.is_connected() {
            // Refresh the signal strength every few seconds until the link drops.
            loop {
                RSSI.store(controller.rssi().unwrap_or(0), Ordering::Relaxed);
                match select(
                    controller.wait_for_disconnect_async(),
                    Timer::after(RSSI_PERIOD),
                )
                .await
                {
                    Either::First(Ok(info)) => {
                        warn!("Wi-Fi disconnected: {:?}", info.reason);
                        break;
                    }
                    Either::First(Err(e)) => {
                        warn!("Wi-Fi disconnect wait failed: {e:?}");
                        break;
                    }
                    Either::Second(()) => {}
                }
            }
            RSSI.store(0, Ordering::Relaxed);
            Timer::after(RECONNECT_DELAY).await;
        }

        info!("Wi-Fi connecting...");
        match with_timeout(CONNECT_TIMEOUT, controller.connect_async()).await {
            Ok(Ok(ap)) => info!(
                "Wi-Fi connected to '{}' (channel {}, RSSI {} dBm)",
                ap.ssid.as_str(),
                ap.channel,
                controller.rssi().unwrap_or(0)
            ),
            Ok(Err(e)) => {
                warn!("Wi-Fi connect failed: {e:?}, retrying in 5 s");
                Timer::after(RECONNECT_DELAY).await;
            }
            Err(_) => {
                warn!(
                    "Wi-Fi connect got no answer within {} s, aborting and retrying",
                    CONNECT_TIMEOUT.as_secs()
                );
                // Abort the pending attempt so the next one starts cleanly.
                if let Ok(Err(e)) =
                    with_timeout(RECONNECT_DELAY, controller.disconnect_async()).await
                {
                    warn!("Wi-Fi abort failed: {e:?}");
                }
                Timer::after(RECONNECT_DELAY).await;
            }
        }
    }
}

/// Why [`ntp_time`] failed.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum NtpError {
    /// The server name didn't resolve to an IPv4 address.
    Dns,
    /// The UDP socket couldn't be bound.
    Socket,
    /// No reply within 5 s.
    Timeout,
    /// The request failed or the reply was rejected.
    Ntp(sntpc::Error),
}

impl core::fmt::Display for NtpError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            NtpError::Dns => f.write_str("DNS lookup failed"),
            NtpError::Socket => f.write_str("UDP socket error"),
            NtpError::Timeout => f.write_str("no reply"),
            NtpError::Ntp(e) => write!(f, "{e:?}"),
        }
    }
}

impl core::error::Error for NtpError {}

/// Asks `server` for the time (SNTP, with the `sntpc` crate) and returns
/// Unix seconds.
pub async fn ntp_time(stack: Stack<'_>, server: &str) -> Result<u64, NtpError> {
    let addrs = stack
        .dns_query(server, DnsQueryType::A)
        .await
        .map_err(|_| NtpError::Dns)?;
    let Some(IpAddress::Ipv4(addr)) = addrs.first().copied() else {
        return Err(NtpError::Dns);
    };

    let mut rx_meta = [PacketMetadata::EMPTY; 2];
    let mut rx_buf = [0u8; 128];
    let mut tx_meta = [PacketMetadata::EMPTY; 2];
    let mut tx_buf = [0u8; 128];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    socket.bind(0).map_err(|_| NtpError::Socket)?;
    let socket = UdpSocketWrapper::from(socket);

    let context = NtpContext::new(EmbassyTimestampGenerator::default());
    let request = sntpc::get_time(SocketAddr::new(IpAddr::V4(addr), 123), &socket, context);
    match with_timeout(Duration::from_secs(5), request).await {
        Ok(Ok(time)) => Ok(time.sec()),
        Ok(Err(e)) => Err(NtpError::Ntp(e)),
        Err(_) => Err(NtpError::Timeout),
    }
}

pub use crate::time::DateTime;
