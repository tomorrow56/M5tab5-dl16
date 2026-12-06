/*
 * capture_store.c - see capture_store.h.
 */
#include "capture_store.h"

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_heap_caps.h"
#include "esp_timer.h"

/* Edge positions kept for the median-period estimate. More edges
 * than this are still counted, just not stored. */
#define STATS_EDGE_CAP 65536u

static capture_store_t s_store;
static SemaphoreHandle_t s_mutex;

static void store_free_buffers(capture_store_t *s)
{
    for (int ch = 0; ch < ATK_CHANNELS; ch++) {
        heap_caps_free(s->chan[ch]);
        s->chan[ch] = NULL;
        s->chan_bytes[ch] = 0;
    }
    s->samples = 0;
    s->valid = false;
    s->complete = false;
}

void capture_store_init(void)
{
    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
    }
    memset(&s_store, 0, sizeof(s_store));
}

capture_store_t *capture_store_lock(void)
{
    if (s_mutex == NULL) {
        return NULL;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    return &s_store;
}

void capture_store_unlock(void)
{
    xSemaphoreGive(s_mutex);
}

void capture_store_publish(atk_capture_t *cap, uint32_t rate_mhz,
                           uint32_t depth, double threshold_v,
                           bool selftest)
{
    if (cap == NULL || s_mutex == NULL) {
        return;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    store_free_buffers(&s_store);

    size_t want_bytes = depth / 8;
    uint32_t min_samples = depth;
    for (int ch = 0; ch < ATK_CHANNELS; ch++) {
        size_t have = atk_capture_channel_bytes(cap, ch);
        size_t keep = have < want_bytes ? have : want_bytes;
        /* Detach the buffer from the accumulator (its destroy will
         * free a NULL pointer, which is a no-op). Excess bytes past
         * the requested depth are simply never exposed. */
        s_store.chan[ch] = cap->chan[ch];
        cap->chan[ch] = NULL;
        cap->chan_len[ch] = 0;
        cap->chan_cap[ch] = 0;
        s_store.chan_bytes[ch] = keep;
        uint32_t ch_samples = (uint32_t)(keep * 8);
        if (ch_samples < min_samples) {
            min_samples = ch_samples;
        }
    }
    s_store.rate_mhz = rate_mhz;
    s_store.depth_request = depth;
    s_store.threshold_v = threshold_v;
    s_store.selftest = selftest;
    s_store.captured_uptime_ms = esp_timer_get_time() / 1000;
    s_store.samples = min_samples;
    s_store.complete = cap->complete;
    s_store.valid = true;
    s_store.generation++;
    xSemaphoreGive(s_mutex);
}

void capture_store_clear(void)
{
    if (s_mutex == NULL) {
        return;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    store_free_buffers(&s_store);
    s_store.generation++;
    xSemaphoreGive(s_mutex);
}

uint32_t capture_store_generation(void)
{
    return s_store.generation;
}

int capture_store_sample(const capture_store_t *s, int ch, uint32_t idx)
{
    if (s == NULL || ch < 0 || ch >= ATK_CHANNELS || s->chan[ch] == NULL) {
        return -1;
    }
    if (idx >= s->chan_bytes[ch] * 8) {
        return -1;
    }
    return (s->chan[ch][idx >> 3] >> (idx & 7)) & 1;
}

static int cmp_u32(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}

bool capture_store_stats(const capture_store_t *s, int ch,
                         uint32_t start, uint32_t count,
                         capture_stats_t *out)
{
    if (s == NULL || out == NULL || ch < 0 || ch >= ATK_CHANNELS ||
        s->chan[ch] == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));

    const uint8_t *data = s->chan[ch];
    uint32_t total = (uint32_t)(s->chan_bytes[ch] * 8);
    if (start >= total) {
        return false;
    }
    if (count > total - start) {
        count = total - start;
    }
    if (count == 0) {
        return false;
    }
    const uint32_t end = start + count;

    uint32_t *edges = heap_caps_malloc(STATS_EDGE_CAP * sizeof(uint32_t),
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint32_t n_stored = 0;
    uint64_t ones = 0;
    uint32_t rising = 0, falling = 0;
    /* Level just before the window, so an edge exactly at the window
     * start is counted the same way as one in the middle. */
    int prev = 0;
    if (start > 0) {
        prev = (data[(start - 1) >> 3] >> ((start - 1) & 7)) & 1;
    }

    uint32_t i = start;
    while (i < end) {
        uint8_t byte = data[i >> 3];
        unsigned bit = i & 7;
        /* Whole-byte fast path: a uniform byte matching the previous
         * level contains no edges. */
        if (bit == 0 && end - i >= 8 &&
            ((prev == 0 && byte == 0x00) || (prev == 1 && byte == 0xFF))) {
            if (byte == 0xFF) {
                ones += 8;
            }
            i += 8;
            continue;
        }
        unsigned nbits = 8 - bit;
        if (nbits > end - i) {
            nbits = end - i;
        }
        for (unsigned k = 0; k < nbits; k++) {
            int b = (byte >> (bit + k)) & 1;
            ones += (uint64_t)b;
            if (b && !prev) {
                rising++;
                if (edges != NULL && n_stored < STATS_EDGE_CAP) {
                    edges[n_stored++] = i + k;
                }
            } else if (!b && prev) {
                falling++;
            }
            prev = b;
        }
        i += nbits;
    }

    out->samples = count;
    out->rising = rising;
    out->falling = falling;
    out->duty_pct = 100.0 * (double)ones / (double)count;

    if (edges != NULL && n_stored >= 3) {
        uint32_t n_periods = n_stored - 1;
        for (uint32_t k = 0; k < n_periods; k++) {
            edges[k] = edges[k + 1] - edges[k];
        }
        qsort(edges, n_periods, sizeof(uint32_t), cmp_u32);
        double median = (n_periods % 2)
                            ? (double)edges[n_periods / 2]
                            : 0.5 * ((double)edges[n_periods / 2 - 1] +
                                     (double)edges[n_periods / 2]);
        out->median_period = median;
        if (median > 0 && s->rate_mhz > 0) {
            out->freq_hz = (double)s->rate_mhz * 1e6 / median;
        }
    }
    heap_caps_free(edges);
    return true;
}
