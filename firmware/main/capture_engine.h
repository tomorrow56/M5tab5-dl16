/*
 * capture_engine.h - DL16 capture sequencing for the Tab5 terminal.
 *
 * A single engine task owns the USB command flow (DESIGN.md
 * section 6: wake 0x87 -> config 0x11 -> trigger 0x12 -> read until
 * every channel holds the requested depth or the device reports
 * transfer complete). Finished captures are published to the
 * capture store for the UI. Two run flavours:
 *   - normal:   uses the caller's rate/depth/threshold;
 *   - selftest: starts the DL16's own PWM0 at 1 kHz / 50%, captures
 *               at 1 MHz / depth 400,000 (Buffer + RLE), stops the
 *               PWM and validates CH0 (needs PWM0 jumpered to CH0).
 *
 * Clean-room code (project-original).
 */
#ifndef CAPTURE_ENGINE_H
#define CAPTURE_ENGINE_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CAP_STATE_IDLE = 0, /* no capture yet (or engine not started) */
    CAP_STATE_RUNNING,
    CAP_STATE_DONE,     /* last run finished; store holds the data */
    CAP_STATE_ERROR,    /* last run failed; see status string */
} capture_state_t;

typedef struct {
    uint32_t rate_mhz;   /* one of atk_rates_mhz[] */
    uint32_t depth;      /* samples per channel */
    double threshold_v;  /* -5..+5 V */
    bool selftest;       /* run the PWM self-test sequence instead */
} capture_request_t;

/* Self-test fixed parameters (mirror the Phase 2 smoke test). */
#define CAP_SELFTEST_RATE_MHZ 1u
#define CAP_SELFTEST_DEPTH 400000u
#define CAP_SELFTEST_PWM_HZ 1000u

/* Spawn the engine task. Call once after dl16_usb_init(). */
esp_err_t capture_engine_init(void);

/* True while a DL16 is connected (wraps dl16_usb_connected()). */
bool capture_engine_connected(void);

/*
 * Queue a capture. Returns ESP_ERR_INVALID_STATE when a capture is
 * already running or no DL16 is connected.
 */
esp_err_t capture_engine_start(const capture_request_t *req);

/*
 * Ask the running capture to stop early: the engine sends the stop
 * command (0x15) and publishes whatever was received.
 */
void capture_engine_request_stop(void);

capture_state_t capture_engine_state(void);

/* Short human-readable status (device / progress / result). The
 * returned pointer stays valid; contents are updated by the engine. */
const char *capture_engine_status(void);

#ifdef __cplusplus
}
#endif

#endif /* CAPTURE_ENGINE_H */
