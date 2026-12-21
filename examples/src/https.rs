//! HTTPS requests over the Wi-Fi stack, with Mbed TLS (`mbedtls-rs`).
//!
//! - SHA, RSA and AES run on the ESP32-S3's accelerators; randomness comes
//!   from the TRNG (which owns ADC1).
//! - The server's chain is verified against the Mozilla roots in
//!   [`crate::ca_bundle`] (in flash), and its name against the certificate.
//! - The certificates' validity dates are checked against the time given to
//!   [`set_time`] (from NTP) plus the uptime since. Until it is set, Mbed TLS
//!   treats every certificate as expired, so [`HttpsClient::request`] refuses
//!   to start ([`Error::NoTime`]).
//! - One request per connection (`Connection: close`). The body is sent in
//!   parts, so a large upload (a JPEG) goes out straight from its buffer.
//!
//! Mbed TLS takes about 40 KiB of internal heap per connection (two 16 KiB
//! record buffers and the peer's chain): give the demo a larger heap.

use alloc::ffi::CString;
use core::{
    fmt::Write as _,
    sync::atomic::{AtomicU32, Ordering},
};

use embassy_net::{Stack, dns::DnsQueryType, tcp::TcpSocket};
use embassy_time::{Duration, Instant, with_timeout};
use esp_hal::{
    peripherals::{ADC1, AES, RNG, RSA, SHA},
    rng::{Trng, TrngSource},
};
use log::{info, warn};
use mbedtls_rs::{
    ClientSessionConfig, Session, SessionConfig, Tls,
    io::Write as _,
    sys::{
        hook::{
            backend::esp::{EspAccel, EspAccelQueue, EspHooksGuard},
            timer::{MbedtlsTimer, hook_timer},
            wall_clock::{MbedtlsWallClock, hook_wall_clock},
        },
        mbedtls_ms_time_t, tm,
    },
};
use static_cell::{ConstStaticCell, StaticCell};

use crate::{
    ca_bundle::{CA_BUNDLE, CaBundle},
    http,
    time::{DateTime, weekday},
};

/// TCP buffers of a connection.
const SOCKET_RX: usize = 8192;
const SOCKET_TX: usize = 4096;
/// Connect, handshake and each read or write must finish within this.
const STEP_TIMEOUT: Duration = Duration::from_secs(20);

/// Unix time at boot (the time given to [`set_time`] minus the uptime then),
/// 0 while unknown. 32 bits: the ESP32-S3 has no 64-bit atomics, and Unix
/// time fits until 2106.
static UNIX_AT_BOOT: AtomicU32 = AtomicU32::new(0);

/// Sets the wall clock that certificate dates are checked against, e.g.
/// from NTP. Call it before the first request, and again whenever there is
/// a fresher time.
pub fn set_time(unix: u64) {
    let at_boot = unix.saturating_sub(Instant::now().as_secs());
    UNIX_AT_BOOT.store(u32::try_from(at_boot).unwrap_or(0), Ordering::Relaxed);
}

/// The current Unix time, if [`set_time`] was called.
fn unix_now() -> Option<u64> {
    let at_boot = UNIX_AT_BOOT.load(Ordering::Relaxed);
    (at_boot != 0).then(|| u64::from(at_boot) + Instant::now().as_secs())
}

/// Mbed TLS's clocks: a millisecond timer (uptime) and the wall clock.
struct TlsClock;

impl MbedtlsTimer for TlsClock {
    fn now(&self) -> mbedtls_ms_time_t {
        mbedtls_ms_time_t::try_from(Instant::now().as_millis()).unwrap_or(mbedtls_ms_time_t::MAX)
    }
}

impl MbedtlsWallClock for TlsClock {
    /// `None` until [`set_time`]: certificate checks then fail, never pass.
    fn instant(&self) -> Option<tm> {
        let unix = unix_now()?;
        let t = DateTime::from_unix(unix);
        Some(tm {
            tm_sec: t.second.into(),
            tm_min: t.minute.into(),
            tm_hour: t.hour.into(),
            tm_mday: t.day.into(),
            tm_mon: i32::from(t.month) - 1,
            tm_year: t.year - 1900,
            tm_wday: weekday(unix).into(),
            tm_yday: t.day_of_year().into(),
            tm_isdst: 0,
        })
    }
}

/// Why a request failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The host name didn't resolve.
    Dns,
    /// The TCP connection failed.
    Connect,
    /// The TLS handshake failed (or the certificate didn't verify).
    Handshake,
    /// Sending or receiving failed.
    Io,
    /// A step took longer than 20 s (plus the request's own timeout).
    Timeout,
    /// The response was malformed or didn't fit the buffer.
    Response,
    /// The time isn't known yet (see [`set_time`]), so no certificate can
    /// be checked.
    NoTime,
}

/// What every connection shares: the TLS context and the trust store.
pub struct HttpsClient {
    stack: Stack<'static>,
    tls: &'static Tls<'static>,
    bundle: &'static CaBundle<'static>,
    rx: &'static mut [u8; SOCKET_RX],
    tx: &'static mut [u8; SOCKET_TX],
}

impl HttpsClient {
    /// Starts the TRNG and the crypto accelerators and creates the TLS
    /// context. Call once.
    ///
    /// # Panics
    ///
    /// If called twice, if the TRNG doesn't start, or if the TLS context
    /// or the CA bundle can't be set up.
    pub fn new(
        stack: Stack<'static>,
        rng: RNG<'static>,
        adc1: ADC1<'static>,
        sha: SHA<'static>,
        rsa: RSA<'static>,
        aes: AES<'static>,
    ) -> Self {
        // The TRNG must stay enabled while a `Trng` exists: both live forever.
        static TRNG_SOURCE: StaticCell<TrngSource<'static>> = StaticCell::new();
        TRNG_SOURCE.init(TrngSource::new(rng, adc1));
        static TRNG: StaticCell<Trng> = StaticCell::new();
        let trng = TRNG.init(Trng::try_new().expect("the TRNG starts"));

        // The accelerators' work queues are serviced while the queue guard
        // lives, and the Mbed TLS hooks stay registered while the hook guard
        // lives: both are kept forever. The hooks must be in place before any
        // Mbed TLS state exists.
        static ACCEL: StaticCell<EspAccel<'static>> = StaticCell::new();
        let accel = ACCEL.init(EspAccel::new().with_sha(sha).with_rsa(rsa).with_aes(aes));
        static QUEUE: StaticCell<EspAccelQueue<'static, 'static>> = StaticCell::new();
        let queue = QUEUE.init(accel.start());
        static HOOKS: StaticCell<EspHooksGuard<'static>> = StaticCell::new();
        // SAFETY: registered before `Tls::new` below, and never unregistered.
        HOOKS.init(unsafe { queue.hook() });
        // The clocks for certificate dates (and timeouts).
        static CLOCK: TlsClock = TlsClock;
        // SAFETY: before any Mbed TLS state exists; `CLOCK` lives forever.
        unsafe {
            hook_timer(Some(&CLOCK));
            hook_wall_clock(Some(&CLOCK));
        }

        static TLS: StaticCell<Tls<'static>> = StaticCell::new();
        let tls = TLS.init(Tls::new(trng).expect("the TLS context starts"));
        static BUNDLE: StaticCell<CaBundle<'static>> = StaticCell::new();
        let bundle = BUNDLE.init(CaBundle::new(CA_BUNDLE).expect("the CA bundle is valid"));

        // Const-initialized: `StaticCell::init([0; N])` may build the array
        // on the stack first, and the main stack is small.
        static RX: ConstStaticCell<[u8; SOCKET_RX]> = ConstStaticCell::new([0; SOCKET_RX]);
        static TX: ConstStaticCell<[u8; SOCKET_TX]> = ConstStaticCell::new([0; SOCKET_TX]);
        Self {
            stack,
            tls,
            bundle,
            rx: RX.take(),
            tx: TX.take(),
        }
    }

    /// Sends a request to `https://host/path` and reads the response into
    /// `out`. `body` is sent in its parts, one after the other, with
    /// `content_type` (no body: `&[]`). `timeout` is how long the server may
    /// take to answer (long polling needs more than the default).
    ///
    /// Returns the status code and the body's length (the body is at the
    /// start of `out`). `path` is never logged (it may hold a token).
    ///
    /// # Errors
    ///
    /// See [`Error`].
    #[allow(
        clippy::too_many_arguments,
        reason = "an HTTP request simply has this many parts"
    )]
    pub async fn request(
        &mut self,
        method: &str,
        host: &str,
        path: &str,
        content_type: &str,
        body: &[&[u8]],
        timeout: Duration,
        out: &mut [u8],
    ) -> Result<(u16, usize), Error> {
        if unix_now().is_none() {
            return Err(Error::NoTime);
        }
        let addresses = self
            .stack
            .dns_query(host, DnsQueryType::A)
            .await
            .map_err(|_| Error::Dns)?;
        let address = *addresses.first().ok_or(Error::Dns)?;

        let mut socket = TcpSocket::new(self.stack, &mut self.rx[..], &mut self.tx[..]);
        socket.set_timeout(Some(STEP_TIMEOUT + timeout));
        match with_timeout(STEP_TIMEOUT, socket.connect((address, 443))).await {
            Ok(Ok(())) => {}
            Ok(Err(_)) => return Err(Error::Connect),
            Err(_) => return Err(Error::Timeout),
        }

        // The name is the SNI and is checked against the certificate.
        let server_name = CString::new(host).map_err(|_| Error::Dns)?;
        let config = SessionConfig::Client(ClientSessionConfig {
            server_name: Some(server_name.as_c_str()),
            verify_callback: Some(self.bundle.verify_callback()),
            ..Default::default()
        });
        let mut session =
            Session::new(self.tls.reference(), socket, &config).map_err(|_| Error::Handshake)?;
        match with_timeout(STEP_TIMEOUT, session.connect()).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                warn!("TLS handshake with {host} failed: {e:?}");
                return Err(Error::Handshake);
            }
            Err(_) => return Err(Error::Timeout),
        }
        let flags = session.tls_verification_details();
        if flags != 0 {
            warn!("{host}: certificate not trusted (flags 0x{flags:x})");
            return Err(Error::Handshake);
        }

        // Request head, then the body parts.
        let body_len: usize = body.iter().map(|part| part.len()).sum();
        let mut head = alloc::string::String::new();
        let _ = write!(
            head,
            "{method} {path} HTTP/1.1\r\nHost: {host}\r\nUser-Agent: xiao-esp32s3-sense\r\n\
             Connection: close\r\n"
        );
        if !body.is_empty() {
            let _ = write!(
                head,
                "Content-Type: {content_type}\r\nContent-Length: {body_len}\r\n"
            );
        }
        head.push_str("\r\n");
        let send = async {
            session.write_all(head.as_bytes()).await?;
            for part in body {
                session.write_all(part).await?;
            }
            session.flush().await
        };
        match with_timeout(STEP_TIMEOUT + timeout, send).await {
            Ok(Ok(())) => {}
            Ok(Err(_)) => return Err(Error::Io),
            Err(_) => return Err(Error::Timeout),
        }

        // The response, until the body is complete or the server closes.
        let mut len = 0;
        let mut head: Option<http::ResponseHead> = None;
        loop {
            if let Some(h) = head
                && let Some(content_length) = h.content_length
                && len >= h.head_len + content_length
            {
                break;
            }
            if len == out.len() {
                return Err(Error::Response);
            }
            match with_timeout(STEP_TIMEOUT + timeout, session.read(&mut out[len..])).await {
                Ok(Ok(0)) => break,
                Ok(Ok(n)) => len += n,
                // Some servers close without a TLS close-notify.
                Ok(Err(_)) if head.is_some() => break,
                Ok(Err(_)) => return Err(Error::Io),
                Err(_) => return Err(Error::Timeout),
            }
            if head.is_none() {
                head = http::parse_response_head(&out[..len]);
            }
        }
        let _ = with_timeout(Duration::from_secs(2), session.close()).await;

        let head = head.ok_or(Error::Response)?;
        out.copy_within(head.head_len..len, 0);
        let mut body_len = len - head.head_len;
        if head.chunked {
            body_len = http::dechunk(&mut out[..body_len]).ok_or(Error::Response)?;
        } else if let Some(n) = head.content_length {
            if body_len < n {
                return Err(Error::Response);
            }
            body_len = n;
        }
        info!(
            "{method} https://{host}/...: {} ({body_len} bytes)",
            head.status
        );
        Ok((head.status, body_len))
    }
}
