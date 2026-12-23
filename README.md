# XIAO ESP32-S3 Sense Rust examples

[![CI](https://github.com/Hahihula/xiao-s3-sense-rust-examples/actions/workflows/ci.yml/badge.svg)](https://github.com/Hahihula/xiao-s3-sense-rust-examples/actions/workflows/ci.yml)

Bare-metal (`no_std`) Rust demos for the
[Seeed XIAO ESP32-S3 Sense](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/)
(ESP32-S3R8, 8 MB octal PSRAM, 8 MB flash, OV3660 camera, PDM microphone, microSD),
built on [esp-hal](https://github.com/esp-rs/esp-hal) and Embassy.

Sister repositories:
[ESP-VoCat](https://github.com/Hahihula/esp-vocat-rust-examples),
[ESP32-S31-Function-CoreBoard-1](https://github.com/Hahihula/s31-coreboard-rust-examples),
[ESP32-S31-Korvo-1](https://github.com/Hahihula/s31-korvo-1-rust-examples).

## Requirements

- The Xtensa Rust toolchain installed with [`espup`](https://github.com/esp-rs/espup),
  with `~/export-esp.sh` sourced in the shell. `rust-toolchain.toml` pins `esp-1.98.1`
  (`espup install --toolchain-version 1.98.1`); the 1.99 nightly fails to link.
- [`espflash`](https://github.com/esp-rs/espflash) 4.x.
- [CMake](https://cmake.org) (`brew install cmake`). Mbed TLS (the TLS library of demo 14)
  is compiled from C source with the Xtensa GCC that `export-esp.sh` puts on the `PATH`.
  The first build takes a minute longer.
- A USB-C data cable. The USB-C port is the ESP32-S3 native USB (USB-Serial-JTAG), used
  for flashing and for the console.

## Running a demo

Every demo is its own binary in `examples/src/bin/`. From the repository root:

```bash
cargo run --release --bin 00_bringup
```

The cargo runner (`.cargo/config.toml`) flashes the board and then opens the serial
monitor. Press `Ctrl+R` to reset the board and `Ctrl+C` to quit. If flashing fails, hold
**B** (BOOT), press **R** (RESET), then release **B** to enter download mode by hand.

Log verbosity follows `ESP_LOG` (default `info`), for example
`ESP_LOG=debug cargo run --release --bin 00_bringup`.

## Project layout

The repository is a Cargo workspace with three crates:

- **`xiao-esp32s3-sense`**: the board library. Pin map, start-up, PSRAM, user LED, BOOT button,
  touch, temperature sensor, and the Sense board drivers (camera, microphone, microSD).
- **`xiao-esp32s3-sense-app`**: the app-level helper library on top of it. Wi-Fi, NTP,
  HTTP, HTTPS (Mbed TLS), the Telegram Bot API, photos on the SD card.
- **`xiao-esp32s3-sense-examples`** (`examples/`): the demos, plus the few helpers only they
  need.

| Path | Contents |
|------|----------|
| `xiao-esp32s3-sense/src/board.rs` | Board pin map, I2C addresses, `init()`, logger, PSRAM heap, header and camera I2C buses, camera clock rate, user LED (on/off) |
| `xiao-esp32s3-sense/src/led.rs` | User LED dimmed with LEDC PWM (13 bit, 5 kHz, gamma-corrected brightness) |
| `xiao-esp32s3-sense/src/button.rs` | The BOOT button (GPIO0): debounced presses with hold time |
| `xiao-esp32s3-sense/src/touch.rs` | Register-level touch sensor driver for the header pins (esp-hal has none for the S3) |
| `xiao-esp32s3-sense/src/touch_filter.rs` | Touch detection: baseline tracking with hysteresis (host-tested) |
| `xiao-esp32s3-sense/src/temperature.rs` | On-chip temperature sensor: register-level port of ESP-IDF's S3 driver, measuring ranges, eFuse calibration |
| `xiao-esp32s3-sense/src/microphone.rs` | PDM microphone: I2S0 PDM-to-PCM, 16-bit mono DMA ring buffer that restarts itself after an overflow |
| `xiao-esp32s3-sense/src/camera.rs` | OV3660 camera: SCCB register access, init tables and JPEG frame sizes ported from esp32-camera, LCD_CAM streaming DMA into a ring in internal RAM, frames cut out into PSRAM |
| `xiao-esp32s3-sense/src/jpeg.rs` | Cutting complete JPEG frames out of the camera stream, image size from the JPEG header (host-tested) |
| `xiao-esp32s3-sense/src/jpeg_dc.rs` | Brightness map of a JPEG from the luma DC coefficients only, rejects damaged frames (host-tested against libjpeg) |
| `xiao-esp32s3-sense/src/motion.rs` | Motion detection on brightness maps: adaptive background, exposure compensation, consecutive-frame check (host-tested) |
| `xiao-esp32s3-sense/src/sdcard.rs` | microSD in SPI mode: `embedded-sdmmc` card driver behind a `BlockDevice` wrapper that tolerates cards without a CSD checksum |
| `xiao-esp32s3-sense-app/src/net.rs` | Wi-Fi station with reconnect and signal strength, embassy-net stack with DHCP, DNS check, NTP clock (`sntpc`) |
| `xiao-esp32s3-sense-app/src/http.rs` | Minimal HTTP/1.1: request line, query parameters, response headers, response parsing, chunked bodies (host-tested) |
| `xiao-esp32s3-sense-app/src/time.rs` | UTC dates from Unix time (host-tested) |
| `xiao-esp32s3-sense-app/src/photos.rs` | Photo file names (`M0000042.JPG`) and numbering (host-tested) |
| `xiao-esp32s3-sense-app/src/photo_store.rs` | Photos in `CAM/` on the SD card: save, list, read, delete |
| `xiao-esp32s3-sense-app/src/https.rs` | HTTPS client: Mbed TLS with the SHA/RSA/AES accelerators and the TRNG, certificate check |
| `xiao-esp32s3-sense-app/src/ca_bundle.rs`, `certs/ca-bundle.bin` | Mozilla root certificates in esp-idf's bundle format, looked up in flash |
| `xiao-esp32s3-sense-app/src/telegram.rs` | Telegram Bot API: minimal JSON reader, updates, commands, request bodies (host-tested) |
| `examples/src/demo.rs` | The `start!` macro the demos begin with, `halt` |
| `examples/src/level.rs` | Sound levels: DC blocker, RMS/peak in dBFS, text bar (host-tested) |
| `examples/src/stats.rs` | Randomness statistics: bit count, byte chi-square, unbiased dice (host-tested) |
| `examples/assets/*.html` | The web pages of demos 06, 12 and 13 (embedded with `include_str!`) |
| `examples/build.rs` | Linker script (`linkall.x`) and hints for common link errors |
| `examples/src/bin/NN_*.rs` | The demos |

## Board pin map

| Function | GPIO |
|----------|------|
| BOOT button | 0 (active low) |
| User LED (orange) | 21 (active low) |
| D0-D3 (A0-A3) | 1-4 |
| D4 / D5 (I2C SDA / SCL) | 5 / 6 |
| D6 / D7 (UART0 TX / RX) | 43 / 44 |
| D8 / D9 / D10 (SPI SCK / MISO / MOSI) | 7 / 8 / 9 |
| Sense: microSD CS / SCK / MISO / MOSI | 21 / 7 / 8 / 9 (shared with the LED and D8-D10) |
| Sense: PDM mic CLK / DATA | 42 / 41 |
| Sense: camera XCLK / PCLK / VSYNC / HREF | 10 / 13 / 38 / 47 |
| Sense: camera SIOD / SIOC | 40 / 39 |
| Sense: camera Y2-Y9 | 15, 17, 18, 16, 14, 12, 11, 48 |

## Demos

### 00 — Board bring-up

```bash
cargo run --release --bin 00_bringup
```

Prints chip revision, MAC addresses and eFuse memory info, writes and reads back the
whole 8 MB PSRAM, maps it into the heap and blinks the orange user LED once per second.
Expected: `PSRAM test: 0 bad words`, `Heap: 1 MiB allocation ... OK`.

### 01 — User LED and BOOT button

```bash
cargo run --release --bin 01_led_button
```

The orange user LED is dimmed with LEDC PWM. Its active-low pin is inverted in the GPIO
matrix, so duty 0 is off. The LED plays one of five patterns: blink, breathe,
heartbeat, SOS in Morse code, candle flicker (from the hardware random number generator). A short
press of **B** (BOOT) switches to the next pattern. A press of 1 s or more turns the LED off
and on again. Every press is logged with its duration.

### 02 — Capacitive touch

```bash
cargo run --release --bin 02_touch
```

Reads the touch sensor on D0-D5 and D8 (GPIO1-7). esp-hal has no touch driver for the
ESP32-S3, so the board crate programs the touch FSM directly. Each pin is compared with a
slowly adapting baseline: a touch is a rise of more than 10 % (100 per mille), a release a
fall below 5 %. Every touch and release is logged, the raw counts and per-mille deviations
are printed every two seconds, and the user LED is on while any pin is touched.

Measured on the board: untouched pins read about 19 000-31 000 with ±10 counts of noise.
A finger raises the count by 10 % (a light touch) to 100 % (a firm touch), while the
neighbouring pin picks up at most 7 %.

**D9 and D10 can't be used for touch with the Sense board attached.** They are the
microSD MISO/MOSI lines, their counts run up to 0.25-3.6 million, and the touch FSM then
stops scanning, which freezes the readings of all pins.

### 04 — Temperature sensor and random number generator

```bash
cargo run --release --bin 04_temp_rng
```

First a check of the hardware random number generator, with SAR ADC noise mixed in
(`TrngSource`), which makes it a true random generator: random words and a 128-bit key,
the share of one bits and a byte chi-square over 1 MiB, the throughput (about 3 MiB/s),
and 60 000 die rolls without modulo bias. Then the chip temperature every second, with
min, max and average.

esp-hal's `tsens` driver doesn't support the ESP32-S3, so the board crate has a port of
ESP-IDF's driver, including the measuring ranges and the factory calibration from eFuse.
It reports the **die** temperature, which on this small board is well above the room
temperature: about 50 °C at 240 MHz with the radio off.

**The temperature sensor and esp-hal's true random generator can't run at the same
time.** `TrngSource` uses the temperature sensor as its noise input, and while it exists
the sensor reads a constant around 5 °C. The demo drops the `TrngSource` before it
measures. Don't use `TrngSource::try_disable` for this: it leaves the hardware as it is.

Expected: `Ones: ... = 50.0x %`, `Byte chi-square: ... OK`, and a temperature that rises
slowly after reset.

### 05 — I2C scan and camera detection

```bash
cargo run --release --bin 05_i2c_scan
```

Scans the header I2C bus on D4 (SDA) / D5 (SCL), the Grove I2C of the XIAO expansion
boards, and the camera bus (SCCB) on GPIO40 / GPIO39. The XIAO has no pull-ups on D4/D5,
so the header bus only finds modules that bring their own (Grove modules do).

The camera bus is scanned twice. Without the camera clock nothing answers. The OV3660
only responds on SCCB while its master clock XCLK runs, which the LCD_CAM camera interface
generates (20 MHz on GPIO10). With XCLK the camera shows up at 0x3C, and the demo reads its
chip ID from the 16-bit registers 0x300A/0x300B. OV5640 and the OV2640 of older Sense
boards (0x30, 8-bit registers) are recognised too.

Expected:

```text
Camera bus, camera clock on (20 MHz on GPIO10):
  0x3C: camera (OV3660 / OV5640)
Camera chip ID 0x3660: OV3660 (3 MP)
```

### 06 — Wi-Fi, DHCP, DNS, NTP and a web page

```bash
WIFI_SSID='my network' WIFI_PASSWORD='secret' cargo run --release --bin 06_wifi
```

Attach the U.FL antenna that comes with the board first. The ESP32-S3 supports 2.4 GHz
networks only.

Scans for access points (warns if the configured network isn't among them), connects,
gets an address over DHCP, resolves a host name and gets the time over NTP. Then it
serves a web page on port 80: a button switches the user LED, and the page shows the UTC
time, uptime, Wi-Fi signal strength and free heap, refreshed every 2 s. Open the address
from the log (`Open http://192.168.x.y/ in a browser`). The connection is re-established
automatically if it drops.

HTTP API: `GET /api/status` returns the state as JSON, `GET /api/led?on=1` (or `0`)
switches the LED first.

The credentials are read at build time from the `WIFI_SSID` and `WIFI_PASSWORD`
environment variables (WPA2-Personal, or an open network with an empty password); they
end up in the firmware image. Without `WIFI_SSID` the demo only scans.

esp-radio's default scan listens only 10-20 ms per channel and misses access points; the
demo uses 50-150 ms (ESP-IDF's default is up to 120 ms).

### 07 — Bluetooth LE GATT server

```bash
cargo run --release --bin 07_ble
```

Advertises as `XIAO-S3-Sense` (with the U.FL antenna attached) and offers one custom
service, `b8f1a000-5c6e-4f6b-9d2a-1f3e5a7c9b00`, with two characteristics:

| Characteristic | UUID | Access | Value |
|---|---|---|---|
| LED | `b8f1a001-…` | read, write | 1 byte: 0 = off, other = on |
| BOOT presses | `b8f1a002-…` | read, notify | `u32` little endian, presses since start-up |

Test with a BLE app such as nRF Connect: connect, write `01` / `00` to the LED
characteristic, enable notifications on the BOOT presses characteristic and press **B**.
After a disconnect the LED turns off and the board advertises again. The address is a
static random address derived from the chip's Bluetooth MAC, so it stays the same across
resets.

The BLE host is [trouBLE](https://github.com/embassy-rs/trouble) 0.7, on top of
esp-radio's controller.

### 08 — PDM microphone level meter

```bash
cargo run --release --bin 08_microphone
```

Records the Sense board's PDM microphone (clock GPIO42, data GPIO41) at 16 kHz with I2S0's
hardware PDM-to-PCM filter and prints a level meter four times per second: RMS and peak
in dBFS (0 dBFS is the loudest a 16-bit sample can be) with a bar. A clap, a short peak
far above the background, is marked `CLAP!` and flashes the user LED. Every 5 s the demo
prints the measured sample rate.

The ESP32-S3's PDM receiver has no high-pass filter, so the samples carry a DC offset,
which the demo removes in software. Measured on the board: 15 999 Hz against 16 000
configured, a quiet room at about -68 dBFS RMS.

### 09 — microSD card

```bash
cargo run --release --bin 09_sd_card
```

Insert a FAT16/FAT32 microSD card first. The demo initialises the card over SPI (SCK D8,
MISO D9, MOSI D10, CS GPIO21) and prints its type and capacity, raises the SPI clock from
400 kHz to 25 MHz, lists the root directory, appends a line to `XIAOBOOT.TXT` (the count
goes up with every run) and measures write and read speed with a 1 MiB file, `BENCH.BIN`,
which it checks and deletes again.

The card's chip select is the user LED's pin, so the LED flickers during card access. A
firmware uses either the LED or the card.

Measured with a 16 GB Intenso card: write about 510 KiB/s, read about 945 KiB/s.

That card leaves the CRC7 field of its CSD register (which holds the capacity) at 0.
`embedded-sdmmc` rejects such cards with `RegisterReadError`, although every other access
works. The board crate's `SdCard` therefore reads the CSD itself and skips the checksum
test; the demo reports it as `(its CSD register has no valid CRC7)`.

### 10 — OV3660 camera snapshot

```bash
cargo run --release --bin 10_camera_snapshot
```

Starts the 20 MHz camera clock, checks the sensor's ID (0x3660), configures it for
640 x 480 JPEG (quality 12) and captures ten frames into a buffer in PSRAM. For each
frame it logs the size, the image dimensions read from the JPEG header and the capture
time, then the frame rate. With a FAT-formatted microSD card in the slot, the last frame
is saved as `SNAPnnnn.JPG` (the first free number) to open on a PC.

Measured on the board: frames of about 21 KB at quality 12, 35 ms per frame after the
first, which is the sensor's own rate (25.7 frames/s).

How it works:

- The sensor's register tables and frame-size settings are ported from Espressif's
  [esp32-camera](https://github.com/espressif/esp32-camera) driver (`ov3660.c` from the
  OpenMV project, MIT; `ov3660_settings.h`, Apache-2.0). In JPEG mode the sensor runs a
  10 MHz pixel clock.
- esp-hal's LCD_CAM camera driver receives the 8-bit bus in data-enable mode (HREF gates
  the data), as ESP-IDF does. Its DMA streams continuously into a 47 KiB ring buffer in
  internal RAM (esp-hal's `DmaRxStreamBuf`).
- `Camera::capture` drains the ring every 250 µs and cuts the next complete JPEG
  (`FF D8` ... `FF D9`) out of the stream into a 512 KiB frame buffer in PSRAM
  (`jpeg::FrameAssembler`, unit-tested). Called in a loop it returns every frame.
- When nobody drains the ring, it fills up and the camera stops. The next capture
  restarts it and returns the first complete frame after that, so a frame is never stale.

Frame sizes: QVGA, VGA, SVGA, XGA, HD (1280 x 720), UXGA and QXGA (2048 x 1536); change
`FRAME_SIZE` and `QUALITY` in the demo.

### 11 — Deep sleep with timer and button wake-up

```bash
cargo run --release --bin 11_deep_sleep
```

Every wake-up from deep sleep resets the chip. On each boot the demo counts the boot and
the time spent awake in RTC fast memory (`#[esp_hal::ram(unstable(rtc_fast, persistent))]`),
reads what woke it (power-on, the timer or the BOOT button), appends a line to
`SLEEPLOG.TXT` on the microSD card, stays awake for 5 s and sleeps for 20 s. Press **B**
(BOOT) to wake it early.

```text
boot 2: woken by timer, awake 7 s in total before this boot
reset reason Some(CoreDeepSleep), wake-up sources WakeupReason(EnumSet(Timer))
Appended to SLEEPLOG.TXT on the SD card (2 lines now)
```

Notes:

- The USB console disappears during deep sleep and comes back with every wake-up. A
  monitor that resets the chip when it connects (`cargo run`, `espflash monitor`) turns
  every wake-up into a fresh boot, so the log on the card is the reliable record.
- To flash while the board sleeps, hold **B** and press **R**.
- `RtcSleepConfig::deep()` powers RTC fast memory down; the demo keeps it powered with
  `set_rtc_fastmem_pd_en(false)`, so the counters survive.
- BOOT (GPIO0) wakes the chip through the low-power path (`WakeupConfig::with_low_power_path`)
  on a low level, with its pull-up kept on during the sleep.

### 12 — Camera web streamer (MJPEG)

```bash
WIFI_SSID='my network' WIFI_PASSWORD='secret' cargo run --release --bin 12_camera_stream
```

Connects to Wi-Fi (as in demo 06) and serves the live camera view on port 80. Open the
address from the console (`Open http://.../`) in a browser. The page has the live
stream, start/stop, a snapshot download, the frame size (320 x 240 up to 1600 x 1200) and
a JPEG quality slider. Its status line shows the frame rate, frame size, viewers, signal
strength and free heap.

Measured on the board: 28 frames/s at 640 x 480 and 14 frames/s at 1600 x 1200.

HTTP API:

| Request | Answer |
|---|---|
| `GET /` | the page |
| `GET /stream` | MJPEG stream (`multipart/x-mixed-replace`); also plays in VLC or `ffplay` |
| `GET /capture.jpg` | one fresh JPEG |
| `GET /api/status` | settings and statistics as JSON |
| `GET /api/config?size=vga&quality=12` | sizes `qvga`, `vga`, `svga`, `xga`, `hd`, `uxga`; quality 4 (best) to 63 |

How it works:

- A camera task captures only while someone watches (a stream or a snapshot request) and
  copies each frame into a shared buffer in PSRAM, announcing it through an
  `embassy_sync::watch::Watch`.
- Three server tasks answer connections. Each copies the latest frame into its own PSRAM
  buffer before sending, so a slow viewer doesn't hold up the camera or the others.
- Frame size and quality change at run time without a sensor reset
  (`Camera::configure`).
- Every 10 s the console logs viewers, frame rate, frame size and stream restarts. Restarts
  count while nobody watches; they should not grow during a stream.

### 13 — Time-lapse and motion camera with web gallery

```bash
WIFI_SSID='my network' WIFI_PASSWORD='secret' cargo run --release --bin 13_timelapse_motion
```

Watches the scene at 640 x 480 and saves frames to `CAM/` on the microSD card:

| File | When |
|---|---|
| `T0000001.JPG`, ... | time-lapse, every 30 s (adjustable, 0 = off) |
| `M0000001.JPG`, ... | motion detected, at most one every 2 s |
| `P0000001.JPG`, ... | BOOT pressed, or "Take photo" on the page |

Numbering continues after a restart, so nothing is overwritten. With Wi-Fi, the page at the
address from the console shows a live view, the current motion level, the settings and a
gallery of the photos on the card (open full size, delete), and the files get the real
date from NTP. Without Wi-Fi or without a card the rest still works. Every 5 s the console
logs the frame rate, the brightness-map time, the motion level, bad frames and saved photos.

Measured on the board: 27.7 frames/s with motion detection running on every frame; the
brightness map takes 13 ms per VGA frame, saving a 10 KiB photo about 30 ms.

HTTP API:

| Request | Answer |
|---|---|
| `GET /` | the page |
| `GET /latest.jpg` | a fresh frame |
| `GET /photo/M0000001.JPG` | a photo from the card |
| `GET /api/photos?kind=motion&limit=60` | newest photos first, as JSON (`kind`: `motion`, `timelapse`, `photo`) |
| `GET /api/shoot` | take a photo |
| `GET /api/delete?name=M0000001.JPG` | delete a photo |
| `GET /api/config?timelapse=30&motion=1&permille=15&threshold=14&gap=2` | change settings; returns them as JSON |
| `GET /api/status` | time, frame rate, motion level, counts, signal, heap |

How motion detection works:

- Decoding whole JPEGs would be too slow, so `jpeg_dc::LumaMapper` decodes only the DC
  coefficient of each 8 x 8 luma block, which is the block's average brightness: an 80 x 60
  brightness map per frame. The AC coefficients are still Huffman-decoded (with a 9-bit lookup
  table) and skipped, but there is no inverse DCT or colour conversion.
- The decoder checks that the coded data ends exactly at the end marker. A frame that lost
  data in the camera stream is rejected instead of looking like a big change.
- `motion::MotionDetector` averages the map down to 32 x 24 cells and compares them with a
  background that adapts quickly where nothing changed and slowly where something did, so a
  parked object fades into it. A brightness change of the whole picture (auto exposure, a
  light) is subtracted first.
- Motion means more than 15 per mille of the cells differ by more than 14 brightness steps in
  3 frames in a row, after a 5 s warm-up for auto exposure. All four are settings.

### 14 — Telegram camera bot

```bash
WIFI_SSID='my network' WIFI_PASSWORD='secret' TELEGRAM_TOKEN='123456789:AAH...' \
    TELEGRAM_CHAT_ID=12345678 cargo run --release --bin 14_telegram_bot
```

Demo 13's camera and motion detector, controlled from a Telegram chat. The pictures go to
the chat instead of the SD card.

Setup:

1. Create a bot with [@BotFather](https://t.me/BotFather) (`/newbot`) and copy its token.
2. Build without `TELEGRAM_CHAT_ID` and send the bot any message. It answers with your chat
   id (and controls nothing yet).
3. Rebuild with `TELEGRAM_CHAT_ID`. The bot says "Camera online" and sets its command menu.

| Command | What happens |
|---|---|
| `/photo` (or BOOT) | a picture now |
| `/timelapse 60` | a picture every 60 s, the first one right away (10 to 86400 s, `0` = off) |
| `/motion`, `/motion 30` | a picture when something moves, at most one every 10 s; the number is the changed area in per mille (default 15) |
| `/lowpower`, `/lowpower 30` | motion pictures with the radio off in between (below); the number is the same as for `/motion` |
| `/stop` | time-lapse, motion and low-power mode off |
| `/status` | modes, frame rate, pictures sent, Wi-Fi signal, free heap, uptime |
| `/help`, `/start` | the command list |

Only the chat in `TELEGRAM_CHAT_ID` controls the camera and gets the pictures. Messages from
other chats are logged and ignored, and messages sent more than 2 minutes before the camera
started are skipped, so an old `/photo` doesn't fire after a reboot. The token is part of
every request path and is never logged. A badly formed token (a missing `:`, a `bot`
prefix) gets a warning at start-up that describes its shape without printing it.

How it works:

- The bot long-polls `getUpdates` (25 s). When the camera has a picture, the poll is cut
  short and the picture is uploaded right away (`sendPhoto`, a multipart POST with the JPEG
  sent straight from its PSRAM buffer). The updates of a cut-short poll aren't confirmed yet,
  so Telegram sends them again.
- One HTTPS connection at a time, with Mbed TLS (`mbedtls-rs`). SHA, RSA and AES run on the
  accelerators, and the TRNG supplies the randomness. The server's chain is checked against
  the Mozilla root certificates in flash, and its name against the certificate.
- Certificate validity dates are checked too. Mbed TLS gets the time from NTP (plus the
  uptime since) through the `hook-wall-clock` feature, so the bot waits for NTP before its
  first request. Without a time, every certificate counts as expired, never as valid. At
  start-up a self-test repeats one request with the clock 30 years ahead, which must fail
  (`TLS self-test: an expired certificate is rejected` in the log).
- The camera never waits for the network. Up to 4 pictures wait in PSRAM for their upload. A
  motion or time-lapse picture that finds all 4 buffers taken is skipped and counted in
  `/status`.

Low-power motion capture (`/lowpower`):

1. The bot stays online for 60 s after your last command. Motion pictures are sent right away.
2. Then it disconnects, stops the Wi-Fi driver and powers the radio down. The camera and the
   motion detector keep running.
3. When something moves, the camera takes up to 4 pictures, 1 s apart while the motion lasts,
   and the radio comes back at the first one. A new burst starts at most every 30 s.
4. The bot sends the pictures (the caption has the time they were taken), answers the commands
   that arrived in the meantime, and switches the radio off again. A command keeps it online
   for another 60 s.

While the radio is off the bot can't hear you: `/stop` takes effect at the next motion or when
you press BOOT, which also takes a picture. `/motion` and `/timelapse` end the mode too. If the
network doesn't come up within 60 s, the pictures stay in PSRAM, the radio goes off and the
next attempt is 5 minutes later. Only the radio is switched off: the camera streams and the CPU
runs as before, so this is far from deep-sleep current.

The root certificates (`examples/src/certs/ca-bundle.bin`) are Mozilla's list in esp-idf's
bundle format: each root's name and public key, about 54 KiB of flash and no RAM. Mbed TLS
brings no trust store of its own. Servers renew their certificates every year or so without
any change here, because the bundle holds the roots, and the roots carry no dates in this
format. When Mozilla adds or removes roots, regenerate the file from curl's `cacert.pem`
with esp-idf's `gen_crt_bundle.py` and reflash.

Measured on the board: a 10 KiB VGA photo arrives in about 1.2 s, including the TLS
handshake. The camera runs at 27.7 frames/s and drops to about 22 during handshakes. Each
handshake also costs a few harmless stream restarts.

Memory: the extra internal heap is a static array, so it comes out of the main stack. With
the camera's DMA ring, 160 KiB of extra heap left a 13 KiB stack and the demo overflowed it at
start-up. 112 KiB leaves a 125 KiB stack and enough heap for TLS (about 40 KiB per
connection).

## Using the libraries in your own firmware

`xiao-esp32s3-sense` and `xiao-esp32s3-sense-app` are not on crates.io. Depend on a tagged
release of this repository:

```toml
[dependencies]
xiao-esp32s3-sense = { git = "https://github.com/Hahihula/xiao-s3-sense-rust-examples", tag = "v0.1.0", features = ["log"] }
# Optional: Wi-Fi, NTP, HTTP(S), Telegram, photos on SD.
xiao-esp32s3-sense-app = { git = "https://github.com/Hahihula/xiao-s3-sense-rust-examples", tag = "v0.1.0" }
# Same esp-hal as the board crate; `~` keeps it on 1.2.x (its `unstable` API may change).
esp-hal = { version = "~1.2.2", features = ["esp32s3", "unstable"] }
```

The `log` feature adds `board::init_logger()` (esp-println on the USB-Serial-JTAG console);
leave it off to bring your own logger. Copy `.cargo/config.toml`, `rust-toolchain.toml` and
the `build.rs` of `examples/` for the target, the linker setup and the toolchain pin.

`xiao-esp32s3-sense-app` builds Mbed TLS from C source, so it needs CMake and the Xtensa GCC
from `export-esp.sh` (see [Requirements](#requirements)). Wi-Fi credentials can come from
anywhere at run time: `net::station_config(ssid, password)`, then `net::init_wifi` and
`net::start_wifi` (or `net::start_switchable_wifi` to switch the radio off and on);
`net::start_wifi_from_env` is the shortcut the demos use, reading
`WIFI_SSID` / `WIFI_PASSWORD` at build time. The library never logs the Wi-Fi password, a
bot token, or an HTTPS request path.

## Tests

The hardware-independent modules have unit tests that run on a PC. Give the host
target explicitly and use stable Rust:

```bash
cargo +stable test --workspace --lib --target aarch64-apple-darwin
```

CI ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) runs these tests on Linux, and
with the esp toolchain `cargo fmt --check`, `cargo clippy -D warnings` (the board crate with
and without `log`), the libraries' rustdoc with `-D warnings` and a release build of every
demo. To run the same checks locally:

```bash
cargo fmt --all --check
cargo clippy --workspace --release --lib --bins -- -D warnings
cargo clippy -p xiao-esp32s3-sense --release -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc -p xiao-esp32s3-sense -p xiao-esp32s3-sense-app --no-deps --release
cargo build --workspace --release --bins
```

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
