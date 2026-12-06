/*
 * capture_store.h - shared store for the most recent DL16 capture.
 *
 * The capture engine publishes a finished capture here (taking
 * ownership of the protocol layer's per-channel buffers); the UI
 * reads it to render waveforms and measurements. Samples are stored
 * bit-packed exactly as the device returns them: one byte = 8
 * samples, LSB first, one buffer per channel in PSRAM.
 *
 * Threading: the store is a singleton guarded by a mutex.
 * capture_store_lock() returns the store pointer with the mutex
 * held; callers must not keep it across blocking operations.
 * capture_store_publish() locks internally.
 *
 * Clean-room code (project-original).
 */
#ifndef CAPTURE_STORE_H
#define CAPTURE_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "atk_stream.h" /* atk_capture_t, ATK_CHANNELS */

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Per-channel bit-packed sample bytes (PSRAM, owned). */
    uint8_t *chan[ATK_CHANNELS];
    /* Bytes stored per channel (already truncated to the request). */
    size_t chan_bytes[ATK_CHANNELS];
    uint32_t rate_mhz;       /* sample rate of the capture */
    uint32_t depth_request;  /* samples per channel that were asked for */
    double threshold_v;      /* threshold voltage used for the capture */
    bool selftest;           /* capture came from the PWM self-test */
    int64_t captured_uptime_ms; /* esp_timer time at publish, ms */
    uint32_t samples;        /* usable samples per channel on the common
                                time axis: min over channels of
                                chan_bytes*8, capped at depth_request */
    bool valid;              /* a capture has been published */
    bool complete;           /* device reported transfer complete */
    uint32_t generation;     /* increments on every publish/clear */
} capture_store_t;

/* Edge/measurement statistics over a sample range of one channel. */
typedef struct {
    uint32_t samples;        /* samples actually scanned */
    uint32_t rising;         /* rising edges in range */
    uint32_t falling;        /* falling edges in range */
    double duty_pct;         /* percentage of samples at level 1 */
    double median_period;    /* median rising-to-rising period, samples */
    double freq_hz;          /* rate / median_period; 0 when unknown */
} capture_stats_t;

/* Create the store mutex and clear the store. Call once at boot. */
void capture_store_init(void);

/*
 * Lock the store and return it (NULL if not initialised). The caller
 * must call capture_store_unlock() when done.
 */
capture_store_t *capture_store_lock(void);
void capture_store_unlock(void);

/*
 * Publish a finished capture. Takes ownership of cap's per-channel
 * sample buffers (the caller must still atk_capture_destroy() the
 * accumulator afterwards; its channel pointers are detached here).
 * Each channel is truncated to depth samples. Any previously
 * published capture is freed.
 */
void capture_store_publish(atk_capture_t *cap, uint32_t rate_mhz,
                           uint32_t depth, double threshold_v,
                           bool selftest);

/* Discard the current capture (frees the buffers). */
void capture_store_clear(void);

/* Current generation counter (lock-free read for change polling). */
uint32_t capture_store_generation(void);

/*
 * Value (0/1) of sample idx of channel ch, or -1 when out of range.
 * The store must be locked by the caller.
 */
int capture_store_sample(const capture_store_t *s, int ch, uint32_t idx);

/*
 * Edge statistics for channel ch over [start, start+count) samples
 * (clamped to the captured range). Frequency comes from the median
 * period between rising edges, which stays correct when glitches or
 * a garbage tail inflate the raw edge count (DESIGN.md section 8).
 * Returns false when there is nothing to scan. The store must be
 * locked by the caller; the edge scratch buffer is allocated in
 * PSRAM for the duration of the call.
 */
bool capture_store_stats(const capture_store_t *s, int ch,
                         uint32_t start, uint32_t count,
                         capture_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* CAPTURE_STORE_H */
