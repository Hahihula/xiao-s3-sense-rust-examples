//! Demo 07: Bluetooth LE GATT server.
//!
//! Advertises as `XIAO-S3-Sense` and offers one custom service with two
//! characteristics:
//!
//! - **LED** (read, write): one byte, 0 = off, anything else = on. Writing
//!   switches the orange user LED.
//! - **BOOT presses** (read, notify): a `u32` (little endian) counting the
//!   presses of the BOOT button; a subscribed phone is notified on every
//!   press.
//!
//! Test with a BLE app such as nRF Connect: connect, write `01` / `00` to the
//! LED characteristic, enable notifications on the button characteristic
//! and press BOOT. After a disconnect the board advertises again.
//!
//! The BLE host is [trouBLE](https://github.com/embassy-rs/trouble) on
//! esp-radio's BLE controller. Attach the U.FL antenna.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use core::sync::atomic::{AtomicU32, Ordering};

use bt_hci::controller::ExternalController;
use embassy_executor::Spawner;
use embassy_futures::{join::join, select::select};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use esp_backtrace as _;
use esp_hal::efuse::{self, InterfaceMacAddress};
use esp_radio::ble::controller::BleConnector;
use log::{info, warn};
use trouble_host::prelude::*;
use xiao_esp32s3_sense::{board::UserLed, button::BootButton};
use xiao_esp32s3_sense_examples::demo::halt;

esp_bootloader_esp_idf::esp_app_desc!();

/// Name in the advertisement and the GAP device name.
const NAME: &str = "XIAO-S3-Sense";
/// Max number of connections.
const CONNECTIONS_MAX: usize = 1;
/// Max number of L2CAP channels (signalling + ATT).
const L2CAP_CHANNELS_MAX: usize = 2;
/// The service UUID, little endian, for the advertisement.
const SERVICE_UUID_LE: [u8; 16] = [
    0x00, 0x9b, 0x7c, 0x5a, 0x3e, 0x1f, 0x2a, 0x9d, 0x6b, 0x4f, 0x6e, 0x5c, 0x00, 0xa0, 0xf1, 0xb8,
];

/// BOOT presses since start-up.
static PRESSES: AtomicU32 = AtomicU32::new(0);
/// Raised on every press, so a connected phone gets notified.
static PRESSED: Signal<CriticalSectionRawMutex, u32> = Signal::new();

/// The GATT definitions. In a module so the stack-size lint can be allowed
/// for the code the `gatt_server` macro generates.
#[allow(
    clippy::large_stack_frames,
    reason = "the attribute table built by the macro; created once in main"
)]
mod gatt {
    use trouble_host::prelude::*;

    #[gatt_server]
    pub struct Server {
        pub control: ControlService,
    }

    /// LED control and BOOT button.
    #[gatt_service(uuid = "b8f1a000-5c6e-4f6b-9d2a-1f3e5a7c9b00")]
    pub struct ControlService {
        /// The user LED: 0 = off, other = on.
        #[descriptor(uuid = descriptors::CHARACTERISTIC_USER_DESCRIPTION, read, value = "LED")]
        #[characteristic(uuid = "b8f1a001-5c6e-4f6b-9d2a-1f3e5a7c9b00", read, write, value = 0)]
        pub led: u8,
        /// BOOT presses since start-up.
        #[descriptor(uuid = descriptors::CHARACTERISTIC_USER_DESCRIPTION, read, value = "BOOT presses")]
        #[characteristic(uuid = "b8f1a002-5c6e-4f6b-9d2a-1f3e5a7c9b00", read, notify, value = 0)]
        pub presses: u32,
    }
}

use gatt::Server;

#[allow(
    clippy::large_stack_frames,
    reason = "main holds the BLE host resources and futures for the whole program"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // The BLE controller needs about 30 KiB more internal RAM.
    xiao_esp32s3_sense_examples::start!(
        p,
        "Demo 07: Bluetooth LE GATT server",
        extra_heap = 48 * 1024
    );

    let mut led = UserLed::new(p.GPIO21);
    spawner.spawn(button_task(BootButton::new(p.GPIO0)).expect("spawn button task"));

    let connector = match BleConnector::new(p.BT, Default::default()) {
        Ok(c) => c,
        Err(e) => halt("BLE controller init failed", e).await,
    };
    let controller: ExternalController<_, 1> = ExternalController::new(connector);

    // A static random address from the chip's Bluetooth MAC: the two top
    // bits of the most significant byte must be set.
    let mac = efuse::interface_mac_address(InterfaceMacAddress::Bluetooth);
    let mut bytes = [0u8; 6];
    for (b, m) in bytes.iter_mut().zip(mac.as_bytes().iter().rev()) {
        *b = *m;
    }
    bytes[5] |= 0xC0;
    let address = Address::random(bytes);
    info!("Address: {address:?}");

    let mut resources: HostResources<_, DefaultPacketPool, CONNECTIONS_MAX, L2CAP_CHANNELS_MAX> =
        HostResources::new();
    let stack = trouble_host::new(controller, &mut resources)
        .set_random_address(address)
        .build();
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();

    let server = match Server::new_with_config(GapConfig::Peripheral(PeripheralConfig {
        name: NAME,
        appearance: &appearance::UNKNOWN,
    })) {
        Ok(s) => s,
        Err(e) => halt("GATT server init failed", e).await,
    };

    let _ = join(
        async {
            loop {
                if let Err(e) = runner.run().await {
                    warn!("BLE host error: {e:?}");
                }
            }
        },
        async {
            loop {
                match advertise(&mut peripheral, &server).await {
                    Ok(conn) => {
                        select(
                            gatt_events(&server, &conn, &stack, &mut led),
                            notify_presses(&server, &conn),
                        )
                        .await;
                    }
                    Err(e) => {
                        warn!("advertising failed: {e:?}");
                        embassy_time::Timer::after_secs(1).await;
                    }
                }
            }
        },
    )
    .await;
    unreachable!("the BLE loops never end");
}

/// Counts BOOT presses and raises [`PRESSED`].
#[embassy_executor::task]
async fn button_task(mut button: BootButton<'static>) {
    loop {
        button.next_press().await;
        let n = PRESSES.fetch_add(1, Ordering::Relaxed) + 1;
        info!("BOOT press #{n}");
        PRESSED.signal(n);
    }
}

/// Advertises until a central connects.
#[allow(
    clippy::large_stack_frames,
    reason = "trouble-host's advertise and accept futures; awaited from main"
)]
async fn advertise<'values, 'server, C: Controller>(
    peripheral: &mut Peripheral<'values, C, DefaultPacketPool>,
    server: &'server Server<'values>,
) -> Result<GattConnection<'values, 'server, DefaultPacketPool>, BleHostError<C::Error>> {
    let mut adv_data = [0; 31];
    let adv_len = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::CompleteLocalName(NAME.as_bytes()),
        ],
        &mut adv_data[..],
    )?;
    // The 128-bit service UUID doesn't fit next to the name; it goes into
    // the scan response.
    let mut scan_data = [0; 31];
    let scan_len = AdStructure::encode_slice(
        &[AdStructure::IncompleteServiceUuids128(&[SERVICE_UUID_LE])],
        &mut scan_data[..],
    )?;
    let advertiser = peripheral
        .advertise(
            &Default::default(),
            Advertisement::ConnectableScannableUndirected {
                adv_data: &adv_data[..adv_len],
                scan_data: &scan_data[..scan_len],
            },
        )
        .await?;
    info!("Advertising as '{NAME}'");
    let conn = advertiser.accept().await?.with_attribute_server(server)?;
    info!("Connected: {:?}", conn.raw().peer_address());
    Ok(conn)
}

/// Handles reads, writes and connection events until the central disconnects.
#[allow(
    clippy::large_stack_frames,
    reason = "trouble-host's event and reply futures; awaited from main"
)]
async fn gatt_events<C: Controller, P: PacketPool>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
    stack: &Stack<'_, C, P>,
    led: &mut UserLed<'_>,
) {
    let led_char = server.control.led;
    let reason = loop {
        match conn.next().await {
            GattConnectionEvent::Disconnected { reason } => break reason,
            GattConnectionEvent::RequestConnectionParams(request) => {
                if let Err(e) = request.accept(None, stack).await {
                    warn!("accepting connection parameters failed: {e:?}");
                }
            }
            GattConnectionEvent::Gatt { event } => {
                let led_written =
                    matches!(&event, GattEvent::Write(w) if w.handle() == led_char.handle);
                // Accepting stores a written value in the attribute table.
                match event.accept() {
                    Ok(reply) => reply.send().await,
                    Err(e) => warn!("GATT reply failed: {e:?}"),
                }
                if led_written {
                    let on = server.get(&led_char).is_ok_and(|v| v != 0);
                    led.set(on);
                    info!("BLE: LED {}", if on { "on" } else { "off" });
                }
            }
            _ => {}
        }
    };
    led.set(false);
    info!("Disconnected: {reason:?}");
}

/// Sends the press count to the central on every BOOT press (if it has
/// enabled notifications).
async fn notify_presses<P: PacketPool>(server: &Server<'_>, conn: &GattConnection<'_, '_, P>) {
    let presses = server.control.presses;
    // The value a central reads before the first press.
    let _ = server.set(&presses, &PRESSES.load(Ordering::Relaxed));
    PRESSED.reset();
    loop {
        let n = PRESSED.wait().await;
        if let Err(e) = presses.notify(conn, &n, true).await {
            warn!("notify failed: {e:?}");
            return;
        }
    }
}
