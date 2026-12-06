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

## Capture cancellation and USB recovery

- Each Run follows the known working wake → drain → optional PWM → configure
  → trigger sequence, with a one-second overall limit on stale-record drains.
  Do not insert Stop between wake and trigger: an experimental pre-start
  Stop was removed after a hardware report of zero-frequency Self-test FAIL.
  The user confirmed that Self-test passed again after its removal.
  Previously, continuous stale input could keep a drain running forever and
  Stop was not checked there. The unbounded wait was reproduced in a host test.
- Stop is checked during preparation and at 100 ms receive intervals.
  A Stop queued before the worker starts is preserved. After reaching the
  requested depth, the engine also sends Stop so trailing device data does
  not keep the next Run's drain busy.
- USB OUT completion waits are bounded. A timed-out transfer keeps ownership
  of its buffer until its completion arrives; another write cannot overwrite
  or resubmit it while it is still in flight. If USB remains unresponsive,
  reconnect the DL16 after the displayed error. Cleanup of a disconnected
  device is deferred if an OUT completion is still pending.
- Completion notifications received before any data frame are ignored so
  a delayed completion from the previous capture cannot finalize an empty
  new capture. A host regression reproduces completion-before-data.
- The top status bar identifies wake, drain, configuration, receive and
  final-stop stages. This helps diagnose a Run that cannot progress even
  when other UI controls still work.
- The user confirmed successful Self-test followed by normal Run with
  waveform acquisition on the flashed firmware. Repeated cancellation and
  unplug/replug recovery remain separate, unverified hardware cases.
- Host tests cover continuous input, Stop during preparation/receive and
  while queued, stop-at-depth, stalled OUT writes, late completion, buffer
  ownership and disconnect during a write. These are simulated transport
  tests; real-device repeated Run/Stop and unplug/replug recovery still
  require confirmation.

Run these regressions from the repository root:

```sh
python3 protocol/test/test_capture_engine.py
python3 protocol/test/test_usb_write.py
```

## Threshold control

- The +/- buttons select -5.0 to +5.0 V in 0.1 V steps. The value is sent
  to the DL16 at the start of the next normal **Run**, not immediately and
  not retroactively for an existing capture. **Self-test** always uses 1.6 V.
- LVGL uses `CONFIG_LV_USE_CLIB_SPRINTF=y` so floating-point labels use
  standard `vsnprintf`. The built-in formatter with `LV_USE_FLOAT=0`
  displayed `f V` after the first threshold change and also affected duty
  readouts. Keep the C-library formatter enabled when regenerating config.
- Host regression covers all 101 displayed threshold values, mixed
  float/integer measurement formatting, and threshold command encoding.
  The display failure was reproduced with LVGL's built-in formatter.
  The corrected formatter passes the host test; physical threshold accuracy
  and the corrected on-device button operation remain unverified.

Run the formatting regression from the repository root:

```sh
LVGL=firmware/managed_components/lvgl__lvgl
cc -std=c99 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DLV_CONF_SKIP -DLV_USE_LOG=0 -DLV_USE_ASSERT_NULL=0 \
  -DLV_USE_ASSERT_MALLOC=0 -DLV_USE_FLOAT=0 -DLV_USE_STDLIB_SPRINTF=1 \
  -I"$LVGL" protocol/test/test_ui_printf.c \
  "$LVGL/src/stdlib/clib/lv_sprintf_clib.c" -o /tmp/tab5-test-ui-printf
/tmp/tab5-test-ui-printf
```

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

## USB Power Delivery decoder (before Phase 8)

- Press **USB PD**, then select the channel capturing the active USB-C CC
  signal. This decodes USB PD BMC on CC, not USB D+/D- or legacy VBUS FSK.
  CC1 and CC2 are analyzed individually, not as a differential pair.
- Capture at **4 MHz or higher; 10 MHz is recommended**. The C API accepts
  rates from 3 MHz. It expects bit-packed LSB-first samples with at least
  `ceil(samples / 8)` bytes, as stored by the capture engine.
- Use a suitable USB-C breakout and an appropriately rated input/front end.
  Verify the DL16's input voltage ratings and set the threshold for the CC
  BMC swing; the default 1.6 V may miss it. Do not connect VBUS to an analyzer
  channel. This is passive offline decoding and does not negotiate power.
- BMC edge timing is interpreted at nominal 300 kb/s, independent of signal
  inversion. Packet search requires at least 32 alternating preamble bits
  followed by an exact four-symbol ordered set. All five SOP variants,
  Hard Reset and Cable Reset are recognized. It is a tolerant trace decoder,
  not an electrical-compliance test or arbitrary-bitrate estimator.
- The first 12 packets are shown with the time of the first SOP/reset edge,
  message name/type, header, message ID, revision, object count, SOP roles,
  payload hex and CRC status. Fixed Source Capabilities PDOs additionally
  show mV/mA. Other PDOs, requests, VDMs and extended message types retain
  raw data rather than being fully interpreted.
- Ordinary packets support 0–7 data objects. Extended packets support
  chunked wire payloads (including padding) and unchunked data up to 260
  bytes. `payload` includes the two-byte extended header where present.
  The UI previews the first 32 payload bytes; the C API retains the full
  payload. Chunks are **not reassembled** and no negotiated-contract state
  or PD policy/compliance validation is maintained.
- CRC-32 is checked over the header and payload, separately from the DL16
  vendor CRC. CRC errors, invalid 4b5b symbols, timing errors, malformed
  lengths, missing EOP and truncated captures are reported. A recognized
  packet may have an error: trust its contents only after CRC validation.
  Traces must include the final bit's trailing edge to complete decoding.
- The implementation uses the USB PD specification's BMC, 4b5b, ordered
  set and header formats, without copying another decoder implementation.
  Reference: [USB PD 3.1 v1.6](https://yaakov.me/USB_PD_R3_1%20V1.6%202022-10.pdf),
  sections 5 and 6.
- Synthetic tests cover 120 sample-rate/baud/polarity/SOP combinations,
  known CRC vectors independently checked with Python `zlib`, both resets,
  error recovery, 7-object and maximum-length extended payloads, truncation,
  output limits, partial preambles and deterministic random input.
  The firmware build passes and the USB PD firmware has been flashed with
  hash verification. **USB PD UI operation and real CC waveform/reference-
  analyzer comparison remain unverified.**

Run the USB PD host regression from the repository root:

```sh
cc -std=c99 -Wall -Wextra -Werror -fsanitize=address,undefined -g \
  -Ifirmware/main protocol/test/test_usb_pd.c firmware/main/usb_pd_decode.c \
  -o /tmp/tab5-test-usb-pd
/tmp/tab5-test-usb-pd
```
