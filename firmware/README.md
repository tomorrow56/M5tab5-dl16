# Tab5 × DL16 firmware (Phase 7)

ESP-IDF project for the M5Stack Tab5 (ESP32-P4): USB host driver for
the ALIENTEK DL16, an LVGL waveform UI, cursor/measurement readouts,
the DL16 PWM self-test, and microSD export of the latest capture.

## Toolchain

- **ESP-IDF v5.4.4** at `~/workspace/tools/esp-idf`
  (v5.4.2 does NOT work: the `espressif/usb` component needs the
  `usb_dwc_hal_set_fifo_config()` HAL API that first appears in the
  v5.4 branch after 5.4.2).
- Components (resolved, see `dependencies.lock`):
  `espressif/m5stack_tab5` 1.3.3, `espressif/usb` 1.0.1,
  `espressif/esp_lvgl_port` 2.9.0 (pulls LVGL 9.6.0).

## Build

```sh
. ~/workspace/tools/esp-idf/export.sh
cd ~/workspace/tab5-dl16/firmware
idf.py set-target esp32p4   # once
idf.py build                # produces build/tab5_dl16.bin
```

## Hardware smoke test

1. Flash to a Tab5 (`idf.py -p PORT flash monitor`).
2. Plug the DL16 into the Tab5's **USB-A** port.
3. Wait for `DL16 connected: ...` on the log and in the top status bar.
4. Jumper the DL16's PWM0 output pin to its CH0 input pin.
5. Press **Self-test**. CH0 should report approximately 1000 Hz /
   50% duty and the screen should show `Self-test PASS`.
6. Press **Run** for a normal capture, then drag cursor A/B or pan and
   use Fit/-/+ to inspect the waveform.

## microSD export

- Insert a microSD card before pressing **Save**.
- Each save creates `/sdcard/dl16/capNNNNN/` containing:
  - `ch00.bin` through `ch15.bin`: raw bit-packed bytes
    (1 byte = 8 samples, LSB first)
  - `meta.json`: rate, requested and stored depth, threshold, capture
    completion flag, timestamp, and per-channel byte/sample counts
- FAT long filename support is enabled so `meta.json` can be used
  directly; capture directory and channel names also stay 8.3-safe.
- Saving runs in a background task; Run/Self-test/Save are disabled
  while a save is in progress.

## Protocol decoders

- **UART** decodes the selected channel as idle-high 8N1 with automatic
  estimation from common baud rates; at least four samples/bit are required.
- **I2C** allows SDA/SCL channel selection and displays START, repeated
  START, address/direction, data, ACK/NACK and STOP events.
- **SPI** allows Clock/MOSI/MISO/CS channel selection, Mode 0–3
  (CPOL, CPHA), 8/16-bit words, MSB/LSB first and active-low/high CS.
  It displays the first 48 complete words with MOSI/MISO hex values and
  timestamps of their first sampling edges. Choose four distinct channels.
- The SPI C API supports 1–32-bit words, an optional CS pointer (always
  selected), and a NULL MOSI or MISO pointer for a single data direction.
  All non-NULL channels must contain at least `ceil(samples / 8)` bytes,
  bit-packed LSB-first. UI decoding is bounded to the shortest channel.
- SPI drops incomplete words on CS deassertion and at capture end.
  A clock edge coincident with CS assertion is ignored because its order
  cannot be established. If capture begins with CS active, word alignment
  assumes the next sampling edge begins a word; capture before CS assertion
  for reliable framing. Use a sample rate well above the SPI clock and
  capture stable data around sampling edges.
- UART/I2C synthetic tests passed during Phase 5/6 review. SPI synthetic
  tests cover all four modes, both bit orders and CS polarities, 1–32-bit
  words, consecutive words, CS resets, truncation and output limits.
  Real-bus decoding and official `.atkdl` reference comparison remain
  unverified for all three decoders.
- Phase 7 firmware was flashed to the Tab5 with flash hash verification;
  the user confirmed SPI button operation on hardware on 2026-12-06.

Run the SPI host regression from the repository root:

```sh
cc -std=c99 -Wall -Wextra -Werror -fsanitize=address,undefined -g \
  -Ifirmware/main protocol/test/test_spi.c firmware/main/spi_decode.c \
  -o /tmp/tab5-test-spi
/tmp/tab5-test-spi
```
