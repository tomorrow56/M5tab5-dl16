/*
 * dl16_usb.h - USB host client driver for the ALIENTEK DL16 logic
 * analyzer (VID 0x1A86 / PID 0xFFCC) on the M5Stack Tab5.
 *
 * The driver installs the USB host library through the Tab5 BSP
 * (bsp_usb_host_start(), which also switches on the USB-A connector
 * 5 V rail), registers a usb_host client, and claims interface 0 of
 * the first matching device. Bulk IN traffic runs through a small
 * pipeline of transfers so that one completed transfer equals one
 * "record" for the protocol layer's deinterleave rules (see
 * DESIGN.md section 4/5.2): dl16_usb_read() always returns exactly
 * one record.
 *
 * Clean-room code written against the documented DL16 wire format
 * and the public ESP-IDF / BSP APIs.
 */
#ifndef DL16_USB_H
#define DL16_USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Size of one bulk-IN record buffer (the reference host software
 * reads the DL16 stream in 16 KiB URBs). */
#define DL16_USB_RECORD_SIZE 16384u

/*
 * One-time driver start: powers the Tab5 USB-A connector and installs
 * the USB host library via the BSP, then registers the client and
 * spawns the client task. Safe to call once; later calls return
 * ESP_ERR_INVALID_STATE. Device absence is NOT an error: the driver
 * idles until a DL16 is plugged in.
 */
esp_err_t dl16_usb_init(void);

/* True while a DL16 is enumerated, claimed and ready for transfers. */
bool dl16_usb_connected(void);

/*
 * Blocking bulk OUT write of len bytes (a raw 512 B command or one
 * framed command block) to endpoint 0x02.
 * Returns ESP_OK, ESP_ERR_INVALID_STATE when no device is connected,
 * ESP_ERR_TIMEOUT, or ESP_FAIL on a transfer error.
 */
esp_err_t dl16_usb_write(const uint8_t *data, size_t len, uint32_t timeout_ms);

/*
 * Blocking bulk IN read of a single record from endpoint 0x81.
 * Copies one completed transfer (at most cap bytes) into buf and
 * stores its length in *out_len. cap should be >=
 * DL16_USB_RECORD_SIZE so records are never truncated.
 * Returns ESP_OK, ESP_ERR_INVALID_STATE when disconnected,
 * ESP_ERR_TIMEOUT when no record arrived within timeout_ms, or
 * ESP_FAIL on a transfer error.
 */
esp_err_t dl16_usb_read(uint8_t *buf, size_t cap, size_t *out_len,
                        uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* DL16_USB_H */
