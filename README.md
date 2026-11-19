# XIAO ESP32-S3 Sense Rust examples

Bare-metal (`no_std`) Rust demos for the
[Seeed XIAO ESP32-S3 Sense](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/)
(ESP32-S3R8, 8 MB octal PSRAM, 8 MB flash, OV3660 camera, PDM microphone, microSD),
built on [esp-hal](https://github.com/esp-rs/esp-hal) and Embassy.

Sister repositories:
[ESP-VoCat](https://github.com/Hahihula/vocat-rust-examples),
[ESP32-S31-Function-CoreBoard-1](https://github.com/Hahihula/s31-core-board-examples).

## Requirements

- The Xtensa Rust toolchain installed with [`espup`](https://github.com/esp-rs/espup),
  with `~/export-esp.sh` sourced in the shell. `rust-toolchain.toml` pins `esp-1.98.1`
  (`espup install --toolchain-version 1.98.1`); the 1.99 nightly fails to link.
- [`espflash`](https://github.com/esp-rs/espflash) 4.x.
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

The repository is a Cargo workspace with two crates:

- **`xiao-esp32s3-sense`**: the board library. Pin map, start-up, PSRAM, user LED, and the
  Sense board drivers as they are added.
- **`xiao-esp32s3-sense-examples`** (`examples/`): the demos, plus app-level helpers.

| Path | Contents |
|------|----------|
| `xiao-esp32s3-sense/src/board.rs` | Board pin map, `init()`, logger, PSRAM heap, user LED (on/off) |
| `xiao-esp32s3-sense/src/led.rs` | User LED dimmed with LEDC PWM (13 bit, 5 kHz, gamma-corrected brightness) |
| `xiao-esp32s3-sense/src/button.rs` | The BOOT button (GPIO0): debounced presses with hold time |
| `examples/src/demo.rs` | The `start!` macro the demos begin with, `halt` |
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

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
