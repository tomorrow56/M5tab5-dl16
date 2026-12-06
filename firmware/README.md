# Tab5 × DL16 firmware (Phase 4)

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
