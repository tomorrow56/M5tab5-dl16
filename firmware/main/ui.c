/*
 * ui.c - LVGL waveform UI. See ui.h and DESIGN.md section 8.
 */
#include "ui.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "atk_proto.h"
#include "capture_engine.h"
#include "capture_storage.h"
#include "capture_store.h"
#include "uart_decode.h"
#include "i2c_decode.h"
#include "spi_decode.h"
#include "usb_pd_decode.h"

static const char *TAG = "ui";

/* ---------------- Layout (1280x720 landscape) ------------------- */
#define SCREEN_W 1280
#define TOP_H 48
#define CTL_Y TOP_H
#define CTL_H 58
#define WAVE_Y (CTL_Y + CTL_H) /* 106 */
#define GUTTER_W 76
#define CANVAS_X GUTTER_W
#define CANVAS_W (SCREEN_W - GUTTER_W) /* 1204 */
#define ROW_H 29
#define CANVAS_H (ROW_H * ATK_CHANNELS) /* 464 */
#define SCROLL_Y (WAVE_Y + CANVAS_H + 4) /* 574 */
#define SCROLL_H 8
#define INFO_Y (SCROLL_Y + SCROLL_H + 10) /* 592 */

#define FB_BYTES ((size_t)CANVAS_W * CANVAS_H * 2)

/* ---------------- Colours --------------------------------------- */
static uint16_t rgb565(uint32_t hex)
{
    return (uint16_t)(((hex >> 19) & 0x1Fu) << 11 |
                      ((hex >> 10) & 0x3Fu) << 5 | ((hex >> 3) & 0x1Fu));
}

#define COL_BG rgb565(0x0D1117)
#define COL_SEP rgb565(0x232A33)
#define COL_CURSOR_A rgb565(0xFFEA00)
#define COL_CURSOR_B rgb565(0x00E5FF)

static const uint32_t CH_HEX[ATK_CHANNELS] = {
    0xFF5252, 0xFF9800, 0xFFEB3B, 0x69F0AE, 0x00BFA5, 0x40C4FF,
    0x448AFF, 0x7C4DFF, 0xE040FB, 0xFF4081, 0xB2FF59, 0x64FFDA,
    0xFFAB40, 0xBCAAA4, 0x90A4AE, 0xFFFFFF,
};
static uint16_t s_ch_col[ATK_CHANNELS];

/* ---------------- State ----------------------------------------- */
static uint16_t *s_fb;    /* canvas buffer (LVGL draws from this) */
static uint16_t *s_clean; /* waveform render without cursors */

static lv_obj_t *s_canvas;
static lv_obj_t *s_status_label;
static lv_obj_t *s_run_btn;
static lv_obj_t *s_run_btn_label;
static lv_obj_t *s_selftest_btn;
static lv_obj_t *s_save_btn;
static lv_obj_t *s_save_btn_label;
static lv_obj_t *s_rate_dd;
static lv_obj_t *s_depth_dd;
static lv_obj_t *s_thr_label;
static lv_obj_t *s_cursor_label;
static lv_obj_t *s_meas_label;
static lv_obj_t *s_view_label;
static lv_obj_t *s_save_label;
static lv_obj_t *s_hint_label;
static lv_obj_t *s_scroll_win;
static lv_obj_t *s_ch_label[ATK_CHANNELS];

static const uint32_t DEPTHS[] = {10000, 100000, 400000,
                                  1000000, 4000000, 10000000};
#define DEPTH_COUNT (sizeof(DEPTHS) / sizeof(DEPTHS[0]))

static double s_start; /* first visible sample (view position) */
static double s_spp;   /* samples per pixel */
static uint32_t s_cursor_a, s_cursor_b;
static int s_sel_ch;
static bool s_visible[ATK_CHANNELS];
static int s_thr_tenths = 16; /* 1.6 V */
static uint32_t s_seen_generation;

/* Drag state. */
enum { DRAG_NONE, DRAG_A, DRAG_B, DRAG_PAN } s_drag;
static int32_t s_last_lx;
static int64_t s_last_pan_redraw_us;
static bool s_pan_dirty;

/* Poll-timer caches (avoid redundant LVGL updates). */
static char s_last_status[192];
static char s_last_save_status[192];
static bool s_last_running;
static bool s_last_save_busy;
static bool s_last_save_enabled;
static bool s_last_selftest_disabled;

/* ---------------- Formatting helpers ---------------------------- */

static void fmt_time(char *buf, size_t cap, double sec)
{
    double a = fabs(sec);
    if (a < 1e-6) {
        snprintf(buf, cap, "%.1f ns", sec * 1e9);
    } else if (a < 1e-3) {
        snprintf(buf, cap, "%.1f us", sec * 1e6);
    } else if (a < 1.0) {
        snprintf(buf, cap, "%.3f ms", sec * 1e3);
    } else {
        snprintf(buf, cap, "%.3f s", sec);
    }
}

static void fmt_freq(char *buf, size_t cap, double hz)
{
    if (hz <= 0) {
        snprintf(buf, cap, "--");
    } else if (hz < 1e3) {
        snprintf(buf, cap, "%.1f Hz", hz);
    } else if (hz < 1e6) {
        snprintf(buf, cap, "%.3f kHz", hz / 1e3);
    } else {
        snprintf(buf, cap, "%.3f MHz", hz / 1e6);
    }
}

/* ---------------- Store access helpers -------------------------- */

/* Snapshot of the store header fields the UI needs. */
typedef struct {
    bool valid;
    uint32_t samples;
    uint32_t rate_mhz;
} store_info_t;

static store_info_t store_info(void)
{
    store_info_t info = {false, 0, 0};
    capture_store_t *s = capture_store_lock();
    if (s != NULL) {
        info.valid = s->valid && s->samples > 0;
        info.samples = s->samples;
        info.rate_mhz = s->rate_mhz;
        capture_store_unlock();
    }
    return info;
}

static void clamp_view(store_info_t info)
{
    if (!info.valid) {
        s_start = 0;
        return;
    }
    double window = CANVAS_W * s_spp;
    if (window >= (double)info.samples) {
        s_start = 0;
    } else {
        if (s_start < 0) {
            s_start = 0;
        }
        if (s_start > (double)info.samples - window) {
            s_start = (double)info.samples - window;
        }
    }
    if (s_cursor_a >= info.samples) {
        s_cursor_a = info.samples - 1;
    }
    if (s_cursor_b >= info.samples) {
        s_cursor_b = info.samples - 1;
    }
}

/* ---------------- Waveform rendering ---------------------------- */

static void fb_vline(uint16_t *fb, int32_t x, int32_t y0, int32_t y1,
                     uint16_t col)
{
    if (x < 0 || x >= CANVAS_W) {
        return;
    }
    if (y0 > y1) {
        int32_t t = y0;
        y0 = y1;
        y1 = t;
    }
    if (y0 < 0) {
        y0 = 0;
    }
    if (y1 >= CANVAS_H) {
        y1 = CANVAS_H - 1;
    }
    for (int32_t y = y0; y <= y1; y++) {
        fb[y * CANVAS_W + x] = col;
    }
}

/*
 * Render all channels into s_clean (no cursors). Per pixel column
 * the sample range is reduced to has-low / has-high (min/max
 * decimation): both present -> full-height stroke for that column;
 * a single level -> one pixel, with a vertical connector when the
 * level changes between columns (stepped line look).
 */
static void render_waveform(void)
{
    for (size_t i = 0; i < (size_t)CANVAS_W * CANVAS_H; i++) {
        s_clean[i] = COL_BG;
    }

    capture_store_t *s = capture_store_lock();
    bool valid = s != NULL && s->valid && s->samples > 0;
    uint32_t samples = valid ? s->samples : 0;

    for (int ch = 0; ch < ATK_CHANNELS; ch++) {
        int32_t y0 = ch * ROW_H;
        /* Row separator. */
        uint16_t *sep = &s_clean[(y0 + ROW_H - 1) * CANVAS_W];
        for (int32_t x = 0; x < CANVAS_W; x++) {
            sep[x] = COL_SEP;
        }
        if (!valid || !s_visible[ch] || s->chan[ch] == NULL) {
            continue;
        }
        const uint8_t *data = s->chan[ch];
        uint32_t ch_samples = (uint32_t)(s->chan_bytes[ch] * 8);
        if (ch_samples > samples) {
            ch_samples = samples;
        }
        const int32_t high_y = y0 + 5;
        const int32_t low_y = y0 + ROW_H - 6;
        const uint16_t col = s_ch_col[ch];
        int prev_level = -1;
        bool prev_both = false;

        for (int32_t x = 0; x < CANVAS_W; x++) {
            double fs0 = s_start + x * s_spp;
            if (fs0 >= (double)ch_samples) {
                prev_level = -1;
                prev_both = false;
                continue;
            }
            uint32_t i0 = (uint32_t)fs0;
            uint32_t i1 = (uint32_t)ceil(fs0 + s_spp);
            if (i1 <= i0) {
                i1 = i0 + 1;
            }
            if (i1 > ch_samples) {
                i1 = ch_samples;
            }
            bool has0 = false, has1 = false;
            uint32_t b0 = i0 >> 3, b1 = (i1 - 1) >> 3;
            for (uint32_t b = b0; b <= b1; b++) {
                uint8_t mask = 0xFF;
                if (b == b0) {
                    mask &= (uint8_t)(0xFFu << (i0 & 7u));
                }
                if (b == b1) {
                    mask &= (uint8_t)(0xFFu >> (7u - ((i1 - 1) & 7u)));
                }
                uint8_t v = data[b] & mask;
                if (v != 0) {
                    has1 = true;
                }
                if (v != mask) {
                    has0 = true;
                }
                if (has0 && has1) {
                    break;
                }
            }
            if (has0 && has1) {
                fb_vline(s_clean, x, high_y, low_y, col);
                prev_both = true;
            } else {
                int lvl = has1 ? 1 : 0;
                s_clean[(lvl ? high_y : low_y) * CANVAS_W + x] = col;
                if (prev_level >= 0 && !prev_both && prev_level != lvl) {
                    fb_vline(s_clean, x, high_y, low_y, col);
                }
                prev_level = lvl;
                prev_both = false;
            }
        }
    }
    if (s != NULL) {
        capture_store_unlock();
    }
}

static int32_t cursor_px(uint32_t sample, store_info_t info)
{
    if (!info.valid || s_spp <= 0) {
        return -10000;
    }
    double px = ((double)sample - s_start) / s_spp;
    if (px < -1000 || px > CANVAS_W + 1000) {
        return -10000;
    }
    return (int32_t)lround(px);
}

/* Copy the clean render to the canvas buffer and draw the cursors. */
static void present_surface(void)
{
    memcpy(s_fb, s_clean, FB_BYTES);
    store_info_t info = store_info();
    if (info.valid) {
        int32_t pa = cursor_px(s_cursor_a, info);
        int32_t pb = cursor_px(s_cursor_b, info);
        fb_vline(s_fb, pa, 0, CANVAS_H - 1, COL_CURSOR_A);
        fb_vline(s_fb, pa + 1, 0, CANVAS_H - 1, COL_CURSOR_A);
        fb_vline(s_fb, pb, 0, CANVAS_H - 1, COL_CURSOR_B);
        fb_vline(s_fb, pb + 1, 0, CANVAS_H - 1, COL_CURSOR_B);
    }
    lv_obj_invalidate(s_canvas);

    /* Scroll-position indicator: window fraction of the capture. */
    if (info.valid && info.samples > 0) {
        double frac0 = s_start / (double)info.samples;
        double fracw = (CANVAS_W * s_spp) / (double)info.samples;
        if (fracw > 1.0) {
            fracw = 1.0;
        }
        lv_obj_set_pos(s_scroll_win, (int32_t)(frac0 * CANVAS_W), 0);
        lv_obj_set_size(s_scroll_win, (int32_t)(fracw * CANVAS_W),
                        SCROLL_H);
    } else {
        lv_obj_set_pos(s_scroll_win, 0, 0);
        lv_obj_set_size(s_scroll_win, CANVAS_W, SCROLL_H);
    }
}

/* ---------------- Readout labels -------------------------------- */

static void refresh_cursor_label(void)
{
    store_info_t info = store_info();
    if (!info.valid || info.rate_mhz == 0) {
        lv_label_set_text(s_cursor_label, "A --    B --    |B-A| --");
        lv_label_set_text(s_view_label, "");
        return;
    }
    double rate = (double)info.rate_mhz * 1e6;
    char ta[24], tb[24], td[24], fd[24];
    fmt_time(ta, sizeof(ta), s_cursor_a / rate);
    fmt_time(tb, sizeof(tb), s_cursor_b / rate);
    double dt = fabs((double)s_cursor_b - (double)s_cursor_a) / rate;
    fmt_time(td, sizeof(td), dt);
    if (dt > 0) {
        fmt_freq(fd, sizeof(fd), 1.0 / dt);
    } else {
        snprintf(fd, sizeof(fd), "--");
    }
    lv_label_set_text_fmt(s_cursor_label, "A %s    B %s    |B-A| %s    "
                                          "1/|B-A| %s",
                          ta, tb, td, fd);

    char tp[24], tw[24];
    fmt_time(tp, sizeof(tp), s_spp / rate);
    fmt_time(tw, sizeof(tw), CANVAS_W * s_spp / rate);
    lv_label_set_text_fmt(s_view_label, "View: %s/px, window %s", tp, tw);
}

static void refresh_meas_label(void)
{
    capture_store_t *s = capture_store_lock();
    if (s == NULL || !s->valid || s->samples == 0) {
        if (s != NULL) {
            capture_store_unlock();
        }
        lv_label_set_text(s_meas_label, "Meas: --");
        return;
    }
    uint32_t vstart = s_start >= (double)s->samples
                          ? s->samples - 1
                          : (uint32_t)s_start;
    double want = ceil(CANVAS_W * s_spp);
    uint32_t vcount = want >= (double)(s->samples - vstart)
                          ? s->samples - vstart
                          : (uint32_t)want;
    capture_stats_t m;
    bool ok = capture_store_stats(s, s_sel_ch, vstart, vcount, &m);
    capture_store_unlock();
    if (!ok) {
        lv_label_set_text(s_meas_label, "Meas: --");
        return;
    }
    char f[24];
    fmt_freq(f, sizeof(f), m.freq_hz);
    lv_label_set_text_fmt(
        s_meas_label,
        "CH%d (visible window): %s, duty %.1f%%, rising %" PRIu32
        ", falling %" PRIu32,
        s_sel_ch, f, m.duty_pct, m.rising, m.falling);
}

static void redraw_all(void)
{
    clamp_view(store_info());
    render_waveform();
    present_surface();
    refresh_cursor_label();
    refresh_meas_label();
}

/* ---------------- Control events -------------------------------- */

static void uart_btn_cb(lv_event_t *event)
{
    (void)event;
    enum { PREVIEW_LIMIT = 48 };
    uart_frame_t frames[PREVIEW_LIMIT + 1];
    size_t count = 0;
    uint32_t baud = 0;
    uint32_t rate = 0;
    const int channel = s_sel_ch;
    capture_store_t *store = capture_store_lock();
    if (store != NULL) {
        if (store->valid && store->samples != 0) {
            rate = store->rate_mhz * 1000000u;
            uint32_t samples = store->samples;
            if (store->chan_bytes[channel] < (samples + 7u) / 8u) {
                samples = (uint32_t)(store->chan_bytes[channel] * 8u);
            }
            baud = uart_estimate_baud(store->chan[channel], samples, rate);
            count = uart_decode(store->chan[channel], samples, rate,
                                baud, frames, PREVIEW_LIMIT + 1);
        }
        capture_store_unlock();
    }

    lv_obj_t *dialog = lv_msgbox_create(NULL);
    lv_obj_set_width(dialog, 600);
    lv_obj_set_height(dialog, 510);
    char title[64];
    snprintf(title, sizeof(title), "UART CH%d · 8N1", channel);
    lv_msgbox_add_title(dialog, title);
    lv_msgbox_add_close_button(dialog);
    if (rate == 0) {
        lv_msgbox_add_text(dialog, "Capture a waveform first.");
        return;
    }
    if (baud == 0) {
        lv_msgbox_add_text(dialog, "Baud rate could not be estimated.");
        return;
    }

    const size_t text_capacity = 3200;
    char *text = lv_malloc(text_capacity);
    if (text == NULL) {
        lv_msgbox_add_text(dialog, "Not enough memory to display UART frames.");
        return;
    }
    size_t used = (size_t)snprintf(text, text_capacity,
                                  "Estimated baud: %" PRIu32 "\nTime from capture start    Hex    ASCII\n",
                                  baud);
    for (size_t i = 0; i < count && i < PREVIEW_LIMIT; ++i) {
        char time[24];
        fmt_time(time, sizeof(time), (double)frames[i].start_sample / rate);
        unsigned byte = frames[i].value;
        used += (size_t)snprintf(text + used, text_capacity - used,
                                 "%s    %02X    %c%s\n", time, byte,
                                 byte >= 0x20 && byte <= 0x7e ? (int)byte : '.',
                                 frames[i].framing_error ? "    (framing error)" : "");
    }
    if (count > PREVIEW_LIMIT) {
        snprintf(text + used, text_capacity - used, "Showing first %d frames.", PREVIEW_LIMIT);
    }
    lv_msgbox_add_text(dialog, text);
    lv_free(text);
}

static const char *const CHANNEL_OPTIONS =
    "CH0\nCH1\nCH2\nCH3\nCH4\nCH5\nCH6\nCH7\n"
    "CH8\nCH9\nCH10\nCH11\nCH12\nCH13\nCH14\nCH15";

static void i2c_refresh_cb(lv_event_t *event)
{
    lv_obj_t *content = lv_event_get_user_data(event);
    int sda = lv_dropdown_get_selected(lv_obj_get_child(content, 1));
    int scl = lv_dropdown_get_selected(lv_obj_get_child(content, 3));
    lv_obj_t *result = lv_obj_get_child(content, 4);
    if (sda == scl) {
        lv_label_set_text(result, "Select different SDA and SCL channels.");
        return;
    }

    enum { I2C_PREVIEW_LIMIT = 48 };
    i2c_trace_event_t events[I2C_PREVIEW_LIMIT + 1];
    size_t count = 0;
    uint32_t rate = 0;
    capture_store_t *store = capture_store_lock();
    if (store != NULL) {
        if (store->valid && store->samples != 0) {
            rate = store->rate_mhz * 1000000u;
            uint32_t samples = store->samples;
            const int channels[] = {sda, scl};
            for (size_t i = 0; i < 2; ++i) {
                if (store->chan_bytes[channels[i]] < (samples + 7u) / 8u) {
                    samples = (uint32_t)(store->chan_bytes[channels[i]] * 8u);
                }
            }
            count = i2c_trace_decode(store->chan[sda], store->chan[scl],
                                     samples, events, I2C_PREVIEW_LIMIT + 1);
        }
        capture_store_unlock();
    }
    if (count == 0) {
        lv_label_set_text(result, rate == 0 ? "Capture a waveform first." :
                                               "No I2C START detected.");
        return;
    }

    const size_t capacity = 3600;
    char *text = lv_malloc(capacity);
    if (text == NULL) {
        lv_label_set_text(result, "Not enough memory to display I2C events.");
        return;
    }
    size_t used = (size_t)snprintf(text, capacity, "Time from capture start\n");
    for (size_t i = 0; i < count && i < I2C_PREVIEW_LIMIT; ++i) {
        const i2c_trace_event_t *entry = &events[i];
        const char *ack = entry->ack ? "ACK" : "NACK";
        char time[24];
        char detail[40];
        fmt_time(time, sizeof(time), (double)entry->sample / rate);
        switch (entry->kind) {
        case I2C_TRACE_START:
            snprintf(detail, sizeof(detail), "START");
            break;
        case I2C_TRACE_RESTART:
            snprintf(detail, sizeof(detail), "Repeated START");
            break;
        case I2C_TRACE_STOP:
            snprintf(detail, sizeof(detail), "STOP");
            break;
        case I2C_TRACE_ADDRESS:
            if ((entry->value & 0xf8u) == 0xf0u) {
                snprintf(detail, sizeof(detail), "10-bit header %02X %s",
                         (unsigned)entry->value, ack);
            } else {
                snprintf(detail, sizeof(detail), "Address %02X %s %s",
                         (unsigned)(entry->value >> 1), entry->value & 1 ? "R" : "W", ack);
            }
            break;
        case I2C_TRACE_DATA:
            snprintf(detail, sizeof(detail), "Data %02X %s", (unsigned)entry->value, ack);
            break;
        }
        used += (size_t)snprintf(text + used, capacity - used, "%s    %s\n", time, detail);
    }
    if (count > I2C_PREVIEW_LIMIT) {
        snprintf(text + used, capacity - used, "Showing first %d events.", I2C_PREVIEW_LIMIT);
    }
    lv_label_set_text(result, text);
    lv_free(text);
}

static void i2c_btn_cb(lv_event_t *event)
{
    (void)event;
    lv_obj_t *dialog = lv_msgbox_create(NULL);
    lv_obj_set_size(dialog, 640, 560);
    lv_msgbox_add_title(dialog, "I2C Decoder");
    lv_msgbox_add_close_button(dialog);
    lv_obj_t *content = lv_msgbox_get_content(dialog);

    lv_msgbox_add_text(dialog, "SDA");
    lv_obj_t *sda = lv_dropdown_create(content);
    lv_dropdown_set_options_static(sda, CHANNEL_OPTIONS);
    lv_dropdown_set_selected(sda, s_sel_ch);
    lv_msgbox_add_text(dialog, "SCL");
    lv_obj_t *scl = lv_dropdown_create(content);
    lv_dropdown_set_options_static(scl, CHANNEL_OPTIONS);
    lv_dropdown_set_selected(scl, (s_sel_ch + 1) % ATK_CHANNELS);
    lv_msgbox_add_text(dialog, "");
    lv_obj_add_event_cb(sda, i2c_refresh_cb, LV_EVENT_VALUE_CHANGED, content);
    lv_obj_add_event_cb(scl, i2c_refresh_cb, LV_EVENT_VALUE_CHANGED, content);
    lv_obj_send_event(sda, LV_EVENT_VALUE_CHANGED, NULL);
}

static void spi_refresh_cb(lv_event_t *event)
{
    lv_obj_t *content = lv_event_get_user_data(event);
    lv_obj_t *settings = lv_obj_get_child(content, 0);
    lv_obj_t *result = lv_obj_get_child(content, 1);
    uint32_t selected[8];
    for (int i = 0; i < 8; ++i) {
        lv_obj_t *field = lv_obj_get_child(settings, i);
        selected[i] = lv_dropdown_get_selected(lv_obj_get_child(field, 1));
    }
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            if (selected[i] == selected[j]) {
                lv_label_set_text(result, "Select four different channels.");
                return;
            }
        }
    }
    const spi_config_t config = {
        .mode = (uint8_t)selected[4],
        .word_bits = selected[5] == 0 ? 8 : 16,
        .lsb_first = selected[6] != 0,
        .cs_active_high = selected[7] != 0,
    };
    enum { SPI_PREVIEW_LIMIT = 48 };
    spi_frame_t frames[SPI_PREVIEW_LIMIT + 1];
    size_t count = 0;
    uint32_t rate = 0;
    capture_store_t *store = capture_store_lock();
    if (store != NULL) {
        if (store->valid && store->samples != 0) {
            uint32_t samples = store->samples;
            rate = store->rate_mhz * 1000000u;
            for (int i = 0; i < 4; ++i) {
                if (store->chan_bytes[selected[i]] < (samples + 7u) / 8u) {
                    samples = (uint32_t)(store->chan_bytes[selected[i]] * 8u);
                }
            }
            count = spi_decode(store->chan[selected[0]],
                               store->chan[selected[1]],
                               store->chan[selected[2]],
                               store->chan[selected[3]], samples, &config,
                               frames, SPI_PREVIEW_LIMIT + 1);
        }
        capture_store_unlock();
    }
    if (rate == 0 || count == 0) {
        lv_label_set_text(result, rate == 0 ? "Capture a waveform first." :
                          "No complete SPI words. Check channels/mode/CS.");
        return;
    }
    const size_t capacity = 3600;
    char *text = lv_malloc(capacity);
    if (text == NULL) {
        lv_label_set_text(result, "Not enough memory for SPI preview.");
        return;
    }
    size_t used = (size_t)snprintf(text, capacity,
        "Time of first sampling edge    MOSI    MISO\n");
    for (size_t i = 0; i < count && i < SPI_PREVIEW_LIMIT; ++i) {
        char time[24];
        fmt_time(time, sizeof(time), (double)frames[i].start_sample / rate);
        const int written = snprintf(text + used, capacity - used,
            "%s    %0*" PRIX32 "    %0*" PRIX32 "\n", time,
            config.word_bits / 4, frames[i].mosi,
            config.word_bits / 4, frames[i].miso);
        if (written < 0 || (size_t)written >= capacity - used) {
            break;
        }
        used += (size_t)written;
    }
    if (count > SPI_PREVIEW_LIMIT) {
        snprintf(text + used, capacity - used,
                 "Showing first %d words.", SPI_PREVIEW_LIMIT);
    }
    lv_label_set_text(result, text);
    lv_free(text);
}

static void spi_btn_cb(lv_event_t *event)
{
    (void)event;
    lv_obj_t *dialog = lv_msgbox_create(NULL);
    lv_obj_set_size(dialog, 740, 620);
    lv_msgbox_add_title(dialog, "SPI Decoder");
    lv_msgbox_add_close_button(dialog);
    lv_obj_t *content = lv_msgbox_get_content(dialog);
    lv_obj_t *settings = lv_obj_create(content);
    lv_obj_set_size(settings, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(settings, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_style_pad_all(settings, 4, 0);
    static const char *const names[] = {
        "Clock", "MOSI", "MISO", "CS", "Mode", "Word bits",
        "Bit order", "CS active",
    };
    lv_obj_t *dropdowns[8];
    for (int i = 0; i < 8; ++i) {
        lv_obj_t *field = lv_obj_create(settings);
        lv_obj_set_size(field, 150, LV_SIZE_CONTENT);
        lv_obj_set_style_pad_all(field, 4, 0);
        lv_obj_set_flex_flow(field, LV_FLEX_FLOW_COLUMN);
        lv_label_set_text(lv_label_create(field), names[i]);
        dropdowns[i] = lv_dropdown_create(field);
        lv_obj_set_width(dropdowns[i], LV_PCT(100));
        const char *options = CHANNEL_OPTIONS;
        if (i == 4) {
            options = "0 (0,0)\n1 (0,1)\n2 (1,0)\n3 (1,1)";
        } else if (i == 5) {
            options = "8\n16";
        } else if (i == 6) {
            options = "MSB first\nLSB first";
        } else if (i == 7) {
            options = "Low\nHigh";
        }
        lv_dropdown_set_options_static(dropdowns[i], options);
        if (i < 4) {
            lv_dropdown_set_selected(dropdowns[i],
                                     (s_sel_ch + i) % ATK_CHANNELS);
        }
        lv_obj_add_event_cb(dropdowns[i], spi_refresh_cb,
                            LV_EVENT_VALUE_CHANGED, content);
    }
    lv_msgbox_add_text(dialog, "");
    lv_obj_send_event(dropdowns[0], LV_EVENT_VALUE_CHANGED, NULL);
}

static void append_decode_text(char *text, size_t capacity, size_t *used,
                               const char *format, ...)
{
    if (*used >= capacity - 1u) {
        return;
    }
    va_list args;
    va_start(args, format);
    const int written = vsnprintf(text + *used, capacity - *used, format, args);
    va_end(args);
    if (written > 0) {
        *used = (size_t)written >= capacity - *used ?
                capacity - 1u : *used + (size_t)written;
    }
}

static void usb_pd_refresh_cb(lv_event_t *event)
{
    lv_obj_t *content = lv_event_get_user_data(event);
    lv_obj_t *result = lv_obj_get_child(content, 3);
    const unsigned channel =
        lv_dropdown_get_selected(lv_obj_get_child(content, 1));
    enum { PD_PREVIEW_LIMIT = 12 };
    usb_pd_frame_t *frames = lv_malloc(sizeof(*frames) * (PD_PREVIEW_LIMIT + 1));
    if (frames == NULL) {
        lv_label_set_text(result, "Not enough memory for USB PD decoding.");
        return;
    }
    size_t count = 0;
    uint32_t rate = 0;
    capture_store_t *store = capture_store_lock();
    if (store != NULL) {
        if (store->valid && store->samples != 0) {
            uint32_t samples = store->samples;
            rate = store->rate_mhz * 1000000u;
            if (store->chan_bytes[channel] < (samples + 7u) / 8u) {
                samples = (uint32_t)(store->chan_bytes[channel] * 8u);
            }
            count = usb_pd_decode(store->chan[channel], samples, rate,
                                  frames, PD_PREVIEW_LIMIT + 1);
        }
        capture_store_unlock();
    }
    if (rate < USB_PD_MIN_SAMPLE_RATE || count == 0) {
        lv_label_set_text(result, rate == 0 ? "Capture a waveform first." :
            rate < USB_PD_MIN_SAMPLE_RATE ?
            "Capture at 4 MHz or higher (10 MHz recommended)." :
            "No USB PD packets found. Check CC channel and threshold.");
        lv_free(frames);
        return;
    }
    const size_t capacity = 10000;
    char *text = lv_malloc(capacity);
    if (text == NULL) {
        lv_label_set_text(result, "Not enough memory for USB PD preview.");
        lv_free(frames);
        return;
    }
    size_t used = 0;
    text[0] = '\0';
    for (size_t i = 0; i < count && i < PD_PREVIEW_LIMIT; ++i) {
        const usb_pd_frame_t *frame = &frames[i];
        char time[24];
        fmt_time(time, sizeof(time), (double)frame->start_sample / rate);
        append_decode_text(text, capacity, &used, "%s  %s  %s\n", time,
            usb_pd_ordered_set_name(frame->ordered_set),
            frame->ordered_set >= USB_PD_HARD_RESET ? "Signalling" :
            usb_pd_status_name(frame->status));
        if (!frame->header_valid) {
            continue;
        }
        const unsigned header = frame->header;
        static const char *const revisions[] = {
            "1.0", "2.0", "3.x", "reserved",
        };
        append_decode_text(text, capacity, &used,
            "  %s  hdr=%04X type=%u ID=%u PD%s NDO=%u\n",
            usb_pd_message_name(frame->header), header, header & 31u,
            (header >> 9u) & 7u, revisions[(header >> 6u) & 3u],
            (header >> 12u) & 7u);
        if (frame->ordered_set == USB_PD_SOP) {
            append_decode_text(text, capacity, &used, "  %s / %s\n",
                (header & 0x100u) != 0u ? "Source" : "Sink",
                (header & 0x20u) != 0u ? "DFP" : "UFP");
        }
        if ((header & 0x8000u) != 0u && frame->payload_bytes >= 2u) {
            const unsigned extended = frame->payload[0] |
                                      ((unsigned)frame->payload[1] << 8u);
            append_decode_text(text, capacity, &used,
                "  Extended: size=%u chunked=%u chunk=%u request=%u\n",
                extended & 0x1ffu, extended >> 15u,
                (extended >> 11u) & 15u, (extended >> 10u) & 1u);
        }
        for (unsigned j = 0; j < frame->payload_bytes && j < 32u; ++j) {
            append_decode_text(text, capacity, &used, "%s%02X",
                j == 0u ? "  Raw: " : " ", (unsigned)frame->payload[j]);
        }
        if (frame->payload_bytes != 0u) {
            append_decode_text(text, capacity, &used, "%s\n",
                frame->payload_bytes > 32u ? " ... (first 32 bytes)" : "");
        }
        if (frame->status == USB_PD_OK && (header & 0x801fu) == 1u &&
                frame->ordered_set == USB_PD_SOP) {
            for (unsigned j = 0; j + 4u <= frame->payload_bytes; j += 4u) {
                const uint8_t *data = frame->payload + j;
                const uint32_t pdo = (uint32_t)data[0] |
                    ((uint32_t)data[1] << 8u) | ((uint32_t)data[2] << 16u) |
                    ((uint32_t)data[3] << 24u);
                if ((pdo >> 30u) == 0u) {
                    append_decode_text(text, capacity, &used,
                        "  PDO%u: fixed %u mV / %u mA\n", j / 4u + 1u,
                        (unsigned)((pdo >> 10u) & 0x3ffu) * 50u,
                        (unsigned)(pdo & 0x3ffu) * 10u);
                }
            }
        }
        if (frame->status == USB_PD_BAD_CRC) {
            append_decode_text(text, capacity, &used,
                "  CRC got=%08" PRIX32 " expected=%08" PRIX32 "\n",
                frame->crc_received, frame->crc_expected);
        }
    }
    if (count > PD_PREVIEW_LIMIT) {
        append_decode_text(text, capacity, &used,
                           "Showing first %d packets.\n", PD_PREVIEW_LIMIT);
    }
    lv_label_set_text(result, text);
    lv_free(text);
    lv_free(frames);
}

static void usb_pd_btn_cb(lv_event_t *event)
{
    (void)event;
    lv_obj_t *dialog = lv_msgbox_create(NULL);
    lv_obj_set_size(dialog, 800, 620);
    lv_msgbox_add_title(dialog, "USB Power Delivery (CC / BMC)");
    lv_msgbox_add_close_button(dialog);
    lv_obj_t *content = lv_msgbox_get_content(dialog);
    lv_msgbox_add_text(dialog, "CC channel");
    lv_obj_t *cc = lv_dropdown_create(content);
    lv_dropdown_set_options_static(cc, CHANNEL_OPTIONS);
    lv_dropdown_set_selected(cc, s_sel_ch);
    lv_msgbox_add_text(dialog,
        "300 kb/s CC signal, not USB D+/D-. Use >=4 MHz (10 MHz recommended). "
        "Set a suitable CC threshold and use a rated breakout/input circuit. "
        "Never connect VBUS to the analyzer. Extended chunks are not reassembled.");
    lv_msgbox_add_text(dialog, "");
    lv_obj_add_event_cb(cc, usb_pd_refresh_cb, LV_EVENT_VALUE_CHANGED, content);
    lv_obj_send_event(cc, LV_EVENT_VALUE_CHANGED, NULL);
}

static void run_btn_cb(lv_event_t *e)
{
    (void)e;
    if (capture_engine_state() == CAP_STATE_RUNNING) {
        capture_engine_request_stop();
        return;
    }
    capture_request_t req = {
        .rate_mhz = atk_rates_mhz[lv_dropdown_get_selected(s_rate_dd)],
        .depth = DEPTHS[lv_dropdown_get_selected(s_depth_dd)],
        .threshold_v = s_thr_tenths / 10.0,
        .selftest = false,
    };
    (void)capture_engine_start(&req);
}

static void selftest_btn_cb(lv_event_t *e)
{
    (void)e;
    capture_request_t req = {
        .rate_mhz = CAP_SELFTEST_RATE_MHZ,
        .depth = CAP_SELFTEST_DEPTH,
        .threshold_v = 1.6,
        .selftest = true,
    };
    (void)capture_engine_start(&req);
}

static void save_btn_cb(lv_event_t *e)
{
    (void)e;
    (void)capture_storage_request_save();
}

static void thr_btn_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED &&
        code != LV_EVENT_LONG_PRESSED_REPEAT) {
        return;
    }
    int delta = (int)(intptr_t)lv_event_get_user_data(e);
    s_thr_tenths += delta;
    if (s_thr_tenths > 50) {
        s_thr_tenths = 50;
    }
    if (s_thr_tenths < -50) {
        s_thr_tenths = -50;
    }
    lv_label_set_text_fmt(s_thr_label, "%.1f V", s_thr_tenths / 10.0);
}

static void zoom(double factor)
{
    store_info_t info = store_info();
    if (!info.valid) {
        return;
    }
    double center = s_start + (CANVAS_W / 2.0) * s_spp;
    double spp = s_spp * factor;
    double min_spp = 0.02;
    double max_spp = (double)info.samples / CANVAS_W * 4.0;
    if (spp < min_spp) {
        spp = min_spp;
    }
    if (spp > max_spp) {
        spp = max_spp;
    }
    s_spp = spp;
    s_start = center - (CANVAS_W / 2.0) * s_spp;
    redraw_all();
}

static void zoom_btn_cb(lv_event_t *e)
{
    double factor = (double)(intptr_t)lv_event_get_user_data(e) > 0
                        ? 0.5
                        : 2.0;
    zoom(factor);
}

static void fit_btn_cb(lv_event_t *e)
{
    (void)e;
    store_info_t info = store_info();
    if (!info.valid) {
        return;
    }
    s_spp = (double)info.samples / CANVAS_W;
    s_start = 0;
    redraw_all();
}

static void ch_label_cb(lv_event_t *e)
{
    int ch = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        s_sel_ch = ch;
        for (int i = 0; i < ATK_CHANNELS; i++) {
            lv_obj_set_style_bg_opa(s_ch_label[i],
                                    i == s_sel_ch ? LV_OPA_COVER
                                                  : LV_OPA_TRANSP,
                                    0);
        }
        refresh_meas_label();
    } else if (code == LV_EVENT_LONG_PRESSED) {
        s_visible[ch] = !s_visible[ch];
        lv_obj_set_style_text_opa(s_ch_label[ch],
                                  s_visible[ch] ? LV_OPA_COVER
                                                : LV_OPA_40,
                                  0);
        render_waveform();
        present_surface();
    }
}

/* ---------------- Canvas touch (cursors + pan) ------------------- */

static bool canvas_point(lv_event_t *e, int32_t *lx, int32_t *ly)
{
    (void)e;
    lv_indev_t *indev = lv_indev_active();
    if (indev == NULL) {
        return false;
    }
    lv_point_t p;
    lv_indev_get_point(indev, &p);
    lv_area_t a;
    lv_obj_get_coords(s_canvas, &a);
    *lx = p.x - a.x1;
    *ly = p.y - a.y1;
    return *lx >= 0 && *lx < CANVAS_W && *ly >= 0 && *ly < CANVAS_H;
}

static void canvas_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    int32_t lx, ly;
    store_info_t info = store_info();

    if (code == LV_EVENT_PRESSED) {
        if (!canvas_point(e, &lx, &ly) || !info.valid) {
            s_drag = DRAG_NONE;
            return;
        }
        int32_t pa = cursor_px(s_cursor_a, info);
        int32_t pb = cursor_px(s_cursor_b, info);
        if (abs(lx - pa) <= 10) {
            s_drag = DRAG_A;
        } else if (abs(lx - pb) <= 10) {
            s_drag = DRAG_B;
        } else {
            s_drag = DRAG_PAN;
            s_last_lx = lx;
            s_pan_dirty = false;
        }
        return;
    }

    if (code == LV_EVENT_PRESSING && s_drag != DRAG_NONE) {
        if (!canvas_point(e, &lx, &ly) || !info.valid) {
            return;
        }
        if (s_drag == DRAG_A || s_drag == DRAG_B) {
            double fs = s_start + lx * s_spp;
            uint32_t sample = fs <= 0 ? 0 : (uint32_t)lround(fs);
            if (sample >= info.samples) {
                sample = info.samples - 1;
            }
            uint32_t *target =
                s_drag == DRAG_A ? &s_cursor_a : &s_cursor_b;
            if (*target != sample) {
                *target = sample;
                present_surface();
                refresh_cursor_label();
            }
        } else if (s_drag == DRAG_PAN) {
            int32_t dx = lx - s_last_lx;
            s_last_lx = lx;
            if (dx != 0) {
                s_start -= dx * s_spp;
                clamp_view(info);
                int64_t now = esp_timer_get_time();
                if (now - s_last_pan_redraw_us > 90000) {
                    s_last_pan_redraw_us = now;
                    render_waveform();
                    present_surface();
                    refresh_cursor_label();
                    refresh_meas_label();
                    s_pan_dirty = false;
                } else {
                    s_pan_dirty = true;
                }
            }
        }
        return;
    }

    if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        if (s_drag == DRAG_PAN && s_pan_dirty) {
            redraw_all();
        }
        s_drag = DRAG_NONE;
    }
}

/* ---------------- Poll timer ------------------------------------- */

static void poll_cb(lv_timer_t *t)
{
    (void)t;
    bool conn = capture_engine_connected();
    capture_state_t state = capture_engine_state();
    bool running = state == CAP_STATE_RUNNING;
    bool save_busy = capture_storage_busy();
    store_info_t info = store_info();

    char status[192];
    if (!conn) {
        snprintf(status, sizeof(status),
                 "DL16 not connected - plug it into the USB-A port");
    } else {
        snprintf(status, sizeof(status), "%s",
                 capture_engine_status());
    }
    if (strcmp(status, s_last_status) != 0) {
        strncpy(s_last_status, status, sizeof(s_last_status) - 1);
        s_last_status[sizeof(s_last_status) - 1] = '\0';
        lv_label_set_text(s_status_label, status);
    }
    if (running != s_last_running) {
        s_last_running = running;
        lv_label_set_text(s_run_btn_label, running ? "Stop" : "Run");
    }
    if (save_busy != s_last_save_busy) {
        s_last_save_busy = save_busy;
        lv_label_set_text(s_save_btn_label,
                          save_busy ? "Saving..." : "Save");
        if (save_busy) {
            lv_obj_add_state(s_run_btn, LV_STATE_DISABLED);
        } else {
            lv_obj_remove_state(s_run_btn, LV_STATE_DISABLED);
        }
    }
    bool selftest_disabled = running || save_busy;
    if (selftest_disabled != s_last_selftest_disabled) {
        s_last_selftest_disabled = selftest_disabled;
        if (selftest_disabled) {
            lv_obj_add_state(s_selftest_btn, LV_STATE_DISABLED);
        } else {
            lv_obj_remove_state(s_selftest_btn, LV_STATE_DISABLED);
        }
    }
    bool save_enabled = !running && !save_busy && info.valid;
    if (save_enabled != s_last_save_enabled) {
        s_last_save_enabled = save_enabled;
        if (save_enabled) {
            lv_obj_remove_state(s_save_btn, LV_STATE_DISABLED);
        } else {
            lv_obj_add_state(s_save_btn, LV_STATE_DISABLED);
        }
    }

    char save_status[192];
    capture_storage_status(save_status, sizeof(save_status));
    if (strcmp(save_status, s_last_save_status) != 0) {
        strncpy(s_last_save_status, save_status,
                sizeof(s_last_save_status) - 1);
        s_last_save_status[sizeof(s_last_save_status) - 1] = '\0';
        lv_label_set_text(s_save_label, save_status);
    }

    uint32_t gen = capture_store_generation();
    if (gen != s_seen_generation) {
        s_seen_generation = gen;
        if (info.valid) {
            s_spp = (double)info.samples / CANVAS_W;
            if (s_spp < 0.02) {
                s_spp = 0.02;
            }
            s_start = 0;
            s_cursor_a = info.samples / 10;
            s_cursor_b = info.samples * 6 / 10;
            lv_obj_set_hidden(s_hint_label, true);
        } else {
            lv_obj_set_hidden(s_hint_label, false);
        }
        redraw_all();
    }
}

/* ---------------- Widget construction ---------------------------- */

static lv_obj_t *make_bar(lv_obj_t *parent, int32_t y, int32_t h,
                          uint32_t bg)
{
    lv_obj_t *bar = lv_obj_create(parent);
    lv_obj_set_pos(bar, 0, y);
    lv_obj_set_size(bar, SCREEN_W, h);
    lv_obj_set_style_bg_color(bar, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(bar, 0, 0);
    lv_obj_set_style_radius(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_set_scrollable(bar, false);
    return bar;
}

static lv_obj_t *make_label(lv_obj_t *parent, const char *text,
                            int32_t x, int32_t y,
                            const lv_font_t *font, uint32_t color)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_pos(l, x, y);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    return l;
}

static lv_obj_t *make_button(lv_obj_t *parent, const char *text,
                             int32_t x, int32_t y, int32_t w, int32_t h,
                             lv_event_cb_t cb, void *user_data)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_size(b, w, h);
    lv_obj_set_style_text_font(b, &lv_font_montserrat_20, 0);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_center(l);
    if (cb != NULL) {
        lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user_data);
    }
    return b;
}

void ui_init(lv_display_t *disp)
{
    (void)disp;
    for (int i = 0; i < ATK_CHANNELS; i++) {
        s_ch_col[i] = rgb565(CH_HEX[i]);
        s_visible[i] = true;
    }
    s_spp = 1.0;

    s_fb = heap_caps_malloc(FB_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_clean = heap_caps_malloc(FB_BYTES,
                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_fb == NULL || s_clean == NULL) {
        ESP_LOGE(TAG, "canvas buffer allocation failed");
        heap_caps_free(s_fb);
        heap_caps_free(s_clean);
        s_fb = s_clean = NULL;
        return;
    }

    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0B0E12), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_scrollbar_mode(scr, LV_SCROLLBAR_MODE_OFF);

    /* Top bar: title + status + Run/Self-test/Save. */
    lv_obj_t *top = make_bar(scr, 0, TOP_H, 0x141A21);
    make_label(top, "DL16", 10, 12, &lv_font_montserrat_20, 0xFFFFFF);
    s_status_label =
        make_label(top, "Starting...", 90, 15, &lv_font_montserrat_16,
                   0xB0BEC5);
    lv_obj_set_width(s_status_label, 740);
    lv_label_set_long_mode(s_status_label, LV_LABEL_LONG_CLIP);
    s_run_btn = make_button(top, "Run", SCREEN_W - 430, 6, 110, 36,
                            run_btn_cb, NULL);
    s_run_btn_label = lv_obj_get_child(s_run_btn, 0);
    s_selftest_btn = make_button(top, "Self-test", SCREEN_W - 310, 6,
                                 140, 36, selftest_btn_cb, NULL);
    s_save_btn = make_button(top, "Save", SCREEN_W - 160, 6, 150, 36,
                             save_btn_cb, NULL);
    s_save_btn_label = lv_obj_get_child(s_save_btn, 0);
    lv_obj_add_state(s_save_btn, LV_STATE_DISABLED);

    /* Controls bar: rate / depth / threshold selectors. */
    lv_obj_t *ctl = make_bar(scr, CTL_Y, CTL_H, 0x10151B);
    make_label(ctl, "Rate", 10, 19, &lv_font_montserrat_16, 0xB0BEC5);
    s_rate_dd = lv_dropdown_create(ctl);
    lv_dropdown_set_options(s_rate_dd,
                            "1 MHz\n2 MHz\n4 MHz\n5 MHz\n10 MHz\n20 MHz\n"
                            "25 MHz\n40 MHz\n50 MHz\n100 MHz\n200 MHz");
    lv_obj_set_pos(s_rate_dd, 58, 11);
    lv_obj_set_size(s_rate_dd, 150, 36);
    lv_obj_set_style_text_font(s_rate_dd, &lv_font_montserrat_16, 0);

    make_label(ctl, "Depth", 226, 19, &lv_font_montserrat_16, 0xB0BEC5);
    s_depth_dd = lv_dropdown_create(ctl);
    lv_dropdown_set_options(s_depth_dd,
                            "10 k\n100 k\n400 k\n1 M\n4 M\n10 M");
    lv_dropdown_set_selected(s_depth_dd, 2);
    lv_obj_set_pos(s_depth_dd, 288, 11);
    lv_obj_set_size(s_depth_dd, 130, 36);
    lv_obj_set_style_text_font(s_depth_dd, &lv_font_montserrat_16, 0);

    make_label(ctl, "Threshold", 436, 19, &lv_font_montserrat_16,
               0xB0BEC5);
    lv_obj_t *minus = make_button(ctl, "-", 546, 11, 44, 36, NULL, NULL);
    lv_obj_add_event_cb(minus, thr_btn_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)-1);
    lv_obj_add_event_cb(minus, thr_btn_cb, LV_EVENT_LONG_PRESSED_REPEAT,
                        (void *)(intptr_t)-1);
    s_thr_label = make_label(ctl, "1.6 V", 596, 19,
                             &lv_font_montserrat_16, 0xFFFFFF);
    lv_obj_set_width(s_thr_label, 72);
    lv_obj_set_style_text_align(s_thr_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_t *plus = make_button(ctl, "+", 674, 11, 44, 36, NULL, NULL);
    lv_obj_add_event_cb(plus, thr_btn_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)1);
    lv_obj_add_event_cb(plus, thr_btn_cb, LV_EVENT_LONG_PRESSED_REPEAT,
                        (void *)(intptr_t)1);
    make_label(ctl, "Tap CH / Hold: hide",
               742, 21, &lv_font_montserrat_14, 0x78909C);
    make_button(ctl, "USB PD", SCREEN_W - 382, 11, 102, 36,
                usb_pd_btn_cb, NULL);
    make_button(ctl, "UART", SCREEN_W - 270, 11, 78, 36, uart_btn_cb, NULL);
    make_button(ctl, "I2C", SCREEN_W - 182, 11, 78, 36, i2c_btn_cb, NULL);
    make_button(ctl, "SPI", SCREEN_W - 94, 11, 84, 36, spi_btn_cb, NULL);

    /* Channel labels (gutter). */
    for (int i = 0; i < ATK_CHANNELS; i++) {
        lv_obj_t *l = lv_label_create(scr);
        lv_label_set_text_fmt(l, "CH%d", i);
        lv_obj_set_pos(l, 0, WAVE_Y + i * ROW_H + 6);
        lv_obj_set_width(l, GUTTER_W - 8);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(CH_HEX[i]), 0);
        lv_obj_set_style_bg_color(l, lv_color_hex(0x263238), 0);
        lv_obj_set_style_bg_opa(l, i == s_sel_ch ? LV_OPA_COVER
                                                 : LV_OPA_TRANSP,
                                0);
        lv_obj_set_clickable(l, true);
        lv_obj_set_user_data(l, (void *)(intptr_t)i);
        lv_obj_add_event_cb(l, ch_label_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_add_event_cb(l, ch_label_cb, LV_EVENT_LONG_PRESSED, NULL);
        s_ch_label[i] = l;
    }

    /* Waveform canvas. */
    s_canvas = lv_canvas_create(scr);
    lv_canvas_set_buffer(s_canvas, s_fb, CANVAS_W, CANVAS_H,
                         LV_COLOR_FORMAT_NATIVE);
    lv_obj_set_pos(s_canvas, CANVAS_X, WAVE_Y);
    lv_obj_set_clickable(s_canvas, true);
    lv_obj_add_event_cb(s_canvas, canvas_cb, LV_EVENT_ALL, NULL);

    s_hint_label = make_label(scr, "No capture yet - press Run", 0, 0,
                              &lv_font_montserrat_20, 0x78909C);
    lv_obj_align_to(s_hint_label, s_canvas, LV_ALIGN_CENTER, 0, 0);

    /* Scroll-position indicator. */
    lv_obj_t *track = lv_obj_create(scr);
    lv_obj_set_pos(track, CANVAS_X, SCROLL_Y);
    lv_obj_set_size(track, CANVAS_W, SCROLL_H);
    lv_obj_set_style_bg_color(track, lv_color_hex(0x1A222C), 0);
    lv_obj_set_style_bg_opa(track, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(track, 0, 0);
    lv_obj_set_style_radius(track, 4, 0);
    lv_obj_set_style_pad_all(track, 0, 0);
    lv_obj_set_scrollable(track, false);
    s_scroll_win = lv_obj_create(track);
    lv_obj_set_pos(s_scroll_win, 0, 0);
    lv_obj_set_size(s_scroll_win, CANVAS_W, SCROLL_H);
    lv_obj_set_style_bg_color(s_scroll_win, lv_color_hex(0x4A90D9), 0);
    lv_obj_set_style_bg_opa(s_scroll_win, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_scroll_win, 0, 0);
    lv_obj_set_style_radius(s_scroll_win, 4, 0);
    lv_obj_set_scrollable(s_scroll_win, false);
    lv_obj_set_clickable(s_scroll_win, false);

    /* Bottom readouts + zoom controls. */
    s_cursor_label = make_label(scr, "A --    B --    |B-A| --", 10,
                                INFO_Y, &lv_font_montserrat_16, 0xFFE082);
    s_view_label = make_label(scr, "", 700, INFO_Y,
                              &lv_font_montserrat_16, 0xB0BEC5);
    s_meas_label = make_label(scr, "Meas: --", 10, INFO_Y + 30,
                              &lv_font_montserrat_16, 0xFFFFFF);
    s_save_label = make_label(scr, "Save: ready", 700, INFO_Y + 30,
                              &lv_font_montserrat_16, 0xB0BEC5);
    lv_obj_set_width(s_save_label, 290);
    lv_label_set_long_mode(s_save_label, LV_LABEL_LONG_CLIP);
    make_button(scr, "Fit", 1010, INFO_Y + 4, 80, 44, fit_btn_cb, NULL);
    make_button(scr, "-", 1100, INFO_Y + 4, 56, 44, zoom_btn_cb,
                (void *)(intptr_t)-1);
    make_button(scr, "+", 1166, INFO_Y + 4, 56, 44, zoom_btn_cb,
                (void *)(intptr_t)1);

    s_seen_generation = capture_store_generation();
    render_waveform();
    present_surface();
    lv_timer_create(poll_cb, 250, NULL);
    ESP_LOGI(TAG, "UI ready");
}
