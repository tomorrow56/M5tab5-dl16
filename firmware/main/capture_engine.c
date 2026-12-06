/*
 * capture_engine.c - see capture_engine.h.
 *
 * The command sequence and its stop-at-depth rule are the verified
 * Phase 2 flow (PROTOCOL-NOTES section 6), generalised from fixed
 * smoke-test constants to caller-supplied settings.
 */
#include "capture_engine.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "atk_proto.h"
#include "atk_stream.h"
#include "capture_store.h"
#include "dl16_usb.h"

static const char *TAG = "cap_engine";

#define CAPTURE_BASE_TIMEOUT_MS 30000u
#define DRAIN_TIMEOUT_MS 1000u
#define READ_POLL_MS 100u
#define ENGINE_STACK 12288

/* ---------------- PSRAM allocator for the protocol layer -------- */

static void *psram_alloc(void *user, size_t size)
{
    (void)user;
    return heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

static void *psram_realloc(void *user, void *ptr, size_t size)
{
    (void)user;
    return heap_caps_realloc(ptr, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

static void psram_free(void *user, void *ptr)
{
    (void)user;
    heap_caps_free(ptr);
}

static const atk_allocator_t s_psram_allocator = {
    .alloc = psram_alloc,
    .realloc = psram_realloc,
    .free = psram_free,
    .user = NULL,
};

/* ---------------- Engine state ---------------------------------- */

static SemaphoreHandle_t s_mutex;
static capture_state_t s_state = CAP_STATE_IDLE;
static char s_status[160] = "Starting up";
static capture_request_t s_pending;
static bool s_pending_valid;
static atomic_bool s_stop_requested;
static TaskHandle_t s_task;

static void set_state(capture_state_t st, const char *fmt, ...)
{
    char buf[sizeof(s_status)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_state = st;
    strncpy(s_status, buf, sizeof(s_status) - 1);
    s_status[sizeof(s_status) - 1] = '\0';
    xSemaphoreGive(s_mutex);
}

/* ---------------- USB helpers ----------------------------------- */

/* Read and discard records until the link is quiet for one timeout
 * window (or the device disappears). */
static esp_err_t drain_records(uint32_t quiet_ms)
{
    static uint8_t buf[DL16_USB_RECORD_SIZE];
    const int64_t deadline = esp_timer_get_time() + DRAIN_TIMEOUT_MS * 1000;
    while (!s_stop_requested) {
        const int64_t remaining = deadline - esp_timer_get_time();
        if (remaining < 1000) {
            return ESP_ERR_TIMEOUT;
        }
        uint32_t wait_ms = (uint32_t)(remaining / 1000);
        if (wait_ms > quiet_ms) {
            wait_ms = quiet_ms;
        }
        size_t n = 0;
        const esp_err_t err = dl16_usb_read(buf, sizeof(buf), &n, wait_ms);
        if (err == ESP_ERR_TIMEOUT) {
            return wait_ms == quiet_ms ? ESP_OK : ESP_ERR_TIMEOUT;
        }
        if (err != ESP_OK) {
            return err;
        }
        ESP_LOGD(TAG, "drained %u bytes", (unsigned)n);
    }
    return ESP_ERR_INVALID_STATE;
}

static bool drain_ready(uint32_t quiet_ms)
{
    const esp_err_t err = drain_records(quiet_ms);
    if (s_stop_requested) {
        set_state(CAP_STATE_DONE, "Stopped before capture");
        return false;
    }
    if (err != ESP_OK) {
        set_state(CAP_STATE_ERROR, "USB drain failed (%s); reconnect DL16",
                  esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool send_framed(uint8_t *cmd, uint8_t code, const uint8_t *data,
                        size_t data_len)
{
    size_t frame_len = atk_build_framed(cmd, ATK_BLOCK_SIZE, code, data,
                                        data_len);
    if (frame_len == 0) {
        return false;
    }
    return dl16_usb_write(cmd, frame_len, 2000) == ESP_OK;
}

static void send_pwm(uint8_t *cmd, int index, bool start, uint32_t hz,
                     double duty_pct)
{
    uint8_t data[ATK_PWM_START_LEN];
    size_t len;
    if (start) {
        len = atk_build_pwm_start(data, index, hz, duty_pct);
    } else {
        len = atk_build_pwm_stop(data, index);
    }
    if (len > 0) {
        (void)send_framed(cmd, ATK_CMD_PWM, data, len);
    }
}

/* ---------------- One capture run ------------------------------- */

/*
 * Run one capture with the given settings and publish the result.
 * When selftest is set, PWM0 is driven at 1 kHz / 50% for the
 * duration and CH0 is validated afterwards (rate/depth/threshold of
 * the request are overridden by the self-test constants).
 */
static void run_capture(const capture_request_t *req_in)
{
    static uint8_t cmd[ATK_BLOCK_SIZE];
    static uint8_t record[DL16_USB_RECORD_SIZE];
    capture_request_t req = *req_in;
    esp_err_t err;

    if (req.selftest) {
        req.rate_mhz = CAP_SELFTEST_RATE_MHZ;
        req.depth = CAP_SELFTEST_DEPTH;
        req.threshold_v = 1.6;
    }
    if (s_stop_requested) {
        set_state(CAP_STATE_DONE, "Stopped before capture");
        return;
    }

    ESP_LOGI(TAG, "%s: %u MHz, depth %u, threshold %.1f V, Buffer+RLE",
             req.selftest ? "self-test" : "capture", (unsigned)req.rate_mhz,
             (unsigned)req.depth, req.threshold_v);
    set_state(CAP_STATE_RUNNING, "Waking DL16...");

    /* 1. Wake the FPGA (raw 0x87, state 1), then drain. */
    size_t raw_len = atk_build_wake(cmd);
    err = dl16_usb_write(cmd, raw_len, 2000);
    if (err != ESP_OK) {
        set_state(CAP_STATE_ERROR, "Wake failed (%s)", esp_err_to_name(err));
        return;
    }
    set_state(CAP_STATE_RUNNING, "Draining USB before capture...");
    if (!drain_ready(150)) {
        return;
    }

    /* 2. Self-test only: start PWM0 as the known signal source. */
    if (req.selftest) {
        send_pwm(cmd, 0, true, CAP_SELFTEST_PWM_HZ, 50.0);
        if (!drain_ready(50)) {
            goto stop_pwm;
        }
    }

    /* 3. Configure (0x11) and start (0x12, immediate). */
    atk_rx_t *rx = heap_caps_calloc(1, sizeof(atk_rx_t),
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (rx == NULL || !atk_rx_init(rx, true, &s_psram_allocator)) {
        ESP_LOGE(TAG, "capture accumulator init failed (PSRAM?)");
        heap_caps_free(rx);
        set_state(CAP_STATE_ERROR, "Out of memory (PSRAM)");
        goto stop_pwm;
    }

    const atk_config_t cfg = {
        .rate_mhz = req.rate_mhz,
        .depth = req.depth,
        .trigger_depth = 0, /* builder default: depth / 2 */
        .threshold_v = req.threshold_v,
        .buffer_mode = true,
        .rle = true,
    };
    uint8_t param_data[ATK_PARAM_SETTING_LEN];
    size_t param_len = atk_build_param_setting(param_data, &cfg);
    if (param_len == 0) {
        set_state(CAP_STATE_ERROR, "Unsupported rate %u MHz",
                  (unsigned)req.rate_mhz);
        goto cleanup;
    }
    set_state(CAP_STATE_RUNNING, "Configuring DL16...");
    if (!send_framed(cmd, ATK_CMD_PARAM_SETTING, param_data, param_len)) {
        set_state(CAP_STATE_ERROR, "Config write failed");
        goto cleanup;
    }
    if (!drain_ready(50)) {
        goto cleanup;
    }

    atk_trig_type_t types[ATK_CHANNELS];
    for (int i = 0; i < ATK_CHANNELS; i++) {
        types[i] = ATK_TRIG_NONE;
    }
    uint8_t trig_data[ATK_TRIGGER_PAYLOAD_LEN];
    size_t trig_len = atk_build_trigger(trig_data, types, true);
    if (!send_framed(cmd, ATK_CMD_SIMPLE_TRIGGER, trig_data, trig_len)) {
        set_state(CAP_STATE_ERROR, "Trigger write failed");
        goto cleanup;
    }

    /* 4. Receive until every channel holds the requested depth, the
     * device reports transfer complete (order 6), a stop is
     * requested, or we time out. The device keeps emitting garbage
     * past the requested depth, so stop as soon as the depth is
     * satisfied (DESIGN.md section 6). */
    set_state(CAP_STATE_RUNNING,
              req.selftest ? "Self-test: capturing..." : "Capturing...");
    const size_t want_bytes = req.depth / 8;
    uint32_t timeout_ms = CAPTURE_BASE_TIMEOUT_MS + req.depth / 1000u;
    if (timeout_ms > 180000u) {
        timeout_ms = 180000u;
    }
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    bool depth_reached = false;
    bool read_error = false;
    while (esp_timer_get_time() < deadline) {
        if (s_stop_requested) {
            break;
        }
        size_t n = 0;
        err = dl16_usb_read(record, sizeof(record), &n, READ_POLL_MS);
        if (err == ESP_ERR_TIMEOUT) {
            if (rx->cap.complete) {
                break;
            }
            continue;
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "capture read failed: %s", esp_err_to_name(err));
            read_error = true;
            break;
        }
        atk_rx_feed_record(rx, record, n);
        if (rx->cap.complete && rx->cap.data_frames == 0) {
            ESP_LOGW(TAG, "Ignoring completion before capture data");
            rx->cap.complete = false;
            continue;
        }
        if (rx->cap.complete) {
            break;
        }
        depth_reached = true;
        for (int ch = 0; ch < ATK_CHANNELS; ch++) {
            if (atk_capture_channel_bytes(&rx->cap, ch) < want_bytes) {
                depth_reached = false;
                break;
            }
        }
        if (depth_reached) {
            break;
        }
    }
    set_state(CAP_STATE_RUNNING, "Stopping DL16...");
    size_t frame_len = atk_build_stop(cmd, sizeof(cmd));
    const esp_err_t stop_err = dl16_usb_write(cmd, frame_len, 2000);

    ESP_LOGI(TAG,
             "capture done: frames=%" PRIu32 " (data=%" PRIu32
             ", info=%" PRIu32 ", ack=%" PRIu32 ", progress=%" PRIu32
             ", complete=%" PRIu32 ") rle_pairs=%" PRIu32
             " wire_bytes=%" PRIu64 " complete=%d error=%d",
             rx->cap.frames_total, rx->cap.data_frames, rx->cap.info_frames,
             rx->cap.ack_frames, rx->cap.progress_frames,
             rx->cap.complete_frames, rx->cap.rle_pairs, rx->cap.wire_bytes,
             (int)rx->cap.complete, (int)rx->cap.error);

    /* 5. Publish whatever was received (possibly partial). */
    capture_store_publish(&rx->cap, req.rate_mhz, req.depth,
                          req.threshold_v, req.selftest);

    if (stop_err != ESP_OK) {
        set_state(CAP_STATE_ERROR, "USB stop failed (%s); reconnect DL16",
                  esp_err_to_name(stop_err));
    } else if (s_stop_requested) {
        set_state(CAP_STATE_DONE, "Stopped: partial capture shown");
    } else if (read_error) {
        set_state(CAP_STATE_ERROR, "Read error during capture");
    } else if (req.selftest) {
        /* Validate CH0 against the known PWM signal. */
        capture_store_t *store = capture_store_lock();
        capture_stats_t st;
        bool ok = store != NULL &&
                  capture_store_stats(store, 0, 0, store->samples, &st);
        double freq = ok ? st.freq_hz : 0.0;
        double duty = ok ? st.duty_pct : 0.0;
        uint32_t samples = store != NULL ? store->samples : 0;
        if (store != NULL) {
            capture_store_unlock();
        }
        ESP_LOGI(TAG, "self-test CH0: freq=%.1f Hz duty=%.1f%% samples=%u",
                 freq, duty, (unsigned)samples);
        if (ok && samples >= req.depth && freq > 900.0 && freq < 1100.0 &&
            duty > 40.0 && duty < 60.0) {
            set_state(CAP_STATE_DONE,
                      "Self-test PASS: CH0 %.1f Hz, duty %.1f%%", freq, duty);
        } else {
            set_state(CAP_STATE_DONE,
                      "Self-test FAIL: %u samples, CH0 %.1f Hz, duty %.1f%% "
                      "(check PWM0 -> CH0 jumper)",
                      (unsigned)samples, freq, duty);
        }
    } else if (depth_reached || rx->cap.complete) {
        set_state(CAP_STATE_DONE, "Done: %u samples @ %u MHz",
                  (unsigned)req.depth, (unsigned)req.rate_mhz);
    } else {
        set_state(CAP_STATE_DONE, "Timed out: partial capture shown");
    }

cleanup:
    atk_rx_destroy(rx);
    heap_caps_free(rx);
stop_pwm:
    /* 6. Self-test only: stop PWM0 again (harmless otherwise). */
    if (req.selftest && dl16_usb_connected()) {
        send_pwm(cmd, 0, false, 0, 0);
    }
}

/* ---------------- Engine task / public API ---------------------- */

static void engine_task(void *arg)
{
    (void)arg;
    set_state(CAP_STATE_IDLE, "Waiting for DL16");
    while (1) {
        /* Sleep until capture_engine_start() notifies us. */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        capture_request_t req;
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        req = s_pending;
        bool valid = s_pending_valid;
        s_pending_valid = false;
        xSemaphoreGive(s_mutex);
        if (!valid) {
            continue;
        }
        if (!dl16_usb_connected()) {
            set_state(CAP_STATE_ERROR, "DL16 not connected");
            continue;
        }
        run_capture(&req);
    }
}

esp_err_t capture_engine_init(void)
{
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_mutex = xSemaphoreCreateMutex();
    if (s_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(engine_task, "cap_engine", ENGINE_STACK, NULL, 5,
                    &s_task) != pdTRUE) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool capture_engine_connected(void)
{
    return dl16_usb_connected();
}

esp_err_t capture_engine_start(const capture_request_t *req)
{
    if (req == NULL || s_task == NULL || !dl16_usb_connected()) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    bool busy = (s_state == CAP_STATE_RUNNING) || s_pending_valid;
    if (!busy) {
        s_stop_requested = false;
        s_pending = *req;
        s_pending_valid = true;
        s_state = CAP_STATE_RUNNING;
        snprintf(s_status, sizeof(s_status), "Capture queued...");
    }
    xSemaphoreGive(s_mutex);
    if (busy) {
        return ESP_ERR_INVALID_STATE;
    }
    xTaskNotifyGive(s_task);
    return ESP_OK;
}

void capture_engine_request_stop(void)
{
    s_stop_requested = true;
}

capture_state_t capture_engine_state(void)
{
    if (s_mutex == NULL) {
        return CAP_STATE_IDLE;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    capture_state_t st = s_state;
    xSemaphoreGive(s_mutex);
    return st;
}

const char *capture_engine_status(void)
{
    return s_status;
}
