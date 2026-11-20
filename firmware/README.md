# Tab5 × DL16 firmware (Phase 2)

ESP-IDF project for the M5Stack Tab5 (ESP32-P4): USB host driver for
the ALIENTEK DL16 plus a built-in capture smoke test (DL16 PWM0 at
1 kHz → Buffer+RLE capture at 1 MHz, depth 400,000 → per-channel
statistics on the serial log). No waveform UI yet (Phase 3).

## Toolchain

- **ESP-IDF v5.4.4** at `~/workspace/tools/esp-idf`
  (v5.4.2 does NOT work: the `espressif/usb` component needs the
  `usb_dwc_hal_set_fifo_config()` HAL API that first appears in the
  v5.4 branch after 5.4.2).
- Components (resolved, see `dependencies.lock`):
  `espressif/m5stack_tab5` 1.3.3, `espressif/usb` 1.4.1,
  `espressif/esp_lvgl_port` 2.9.0 (pulls LVGL 9.6.0).

## Build

```sh
. ~/workspace/tools/esp-idf/export.sh
cd ~/workspace/tab5-dl16/firmware
idf.py set-target esp32p4   # once
idf.py build                # produces build/tab5_dl16.bin (~405 KB)
```

## Hardware smoke test (Phase 2 acceptance)

1. Flash to a Tab5 (`idf.py -p PORT flash monitor`).
2. Jumper the DL16's PWM0 output pin to its CH0 input pin.
3. Plug the DL16 into the Tab5's **USB-A** port.
4. The log shows `DL16 connected: ...`, then per-channel statistics;
   CH0 should report ≈1000 Hz / ≈50% duty.
