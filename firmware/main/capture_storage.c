/*
 * capture_storage.c - see capture_storage.h.
 */
#include "capture_storage.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bsp/m5stack_tab5.h"

#include "atk_stream.h"
#include "capture_engine.h"
#include "capture_store.h"

#define STORAGE_TASK_STACK 8192
#define STORAGE_TASK_PRIO 4
#define STORAGE_DIR_MAX 100000u
#define STORAGE_DIR_LEN 96

static const char *TAG = "capture_storage";
static const char *BASE_DIR = BSP_SD_MOUNT_POINT "/dl16";

typedef struct {
    uint32_t rate_mhz;
    uint32_t depth_request;
    uint32_t samples;
    uint32_t generation;
    int64_t captured_uptime_ms;
    double threshold_v;
    bool selftest;
    bool complete;
    size_t chan_bytes[ATK_CHANNELS];
} capture_snapshot_t;

static SemaphoreHandle_t s_status_mutex;
static char s_status[192];
static volatile bool s_busy;
static volatile bool s_started;

static void set_status(const char *fmt, ...)
{
    if (s_status_mutex == NULL) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    char text[sizeof(s_status)];
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    memcpy(s_status, text, sizeof(s_status));
    s_status[sizeof(s_status) - 1] = '\0';
    xSemaphoreGive(s_status_mutex);
}

static bool read_snapshot(capture_snapshot_t *snap)
{
    capture_store_t *s = capture_store_lock();
    if (s == NULL || !s->valid || s->samples == 0) {
        if (s != NULL) {
            capture_store_unlock();
        }
        return false;
    }
    snap->rate_mhz = s->rate_mhz;
    snap->depth_request = s->depth_request;
    snap->samples = s->samples;
    snap->generation = s->generation;
    snap->captured_uptime_ms = s->captured_uptime_ms;
    snap->threshold_v = s->threshold_v;
    snap->selftest = s->selftest;
    snap->complete = s->complete;
    memcpy(snap->chan_bytes, s->chan_bytes, sizeof(snap->chan_bytes));
    capture_store_unlock();
    return true;
}

static bool snapshot_unchanged(const capture_snapshot_t *snap)
{
    capture_store_t *s = capture_store_lock();
    bool same = s != NULL && s->valid && s->samples == snap->samples &&
                s->generation == snap->generation;
    if (same) {
        same = memcmp(s->chan_bytes, snap->chan_bytes,
                      sizeof(snap->chan_bytes)) == 0;
    }
    if (s != NULL) {
        capture_store_unlock();
    }
    return same;
}

static esp_err_t ensure_sdcard(void)
{
    if (bsp_sdcard_get_handle() != NULL) {
        return ESP_OK;
    }
    esp_err_t err = bsp_sdcard_mount();
    if (err != ESP_OK || bsp_sdcard_get_handle() == NULL) {
        (void)bsp_sdcard_unmount();
        return err != ESP_OK ? err : ESP_FAIL;
    }
    return ESP_OK;
}

static bool make_capture_dir(char *dir, size_t cap, uint32_t *seq_out)
{
    if (mkdir(BASE_DIR, 0777) != 0) {
        int err = errno;
        if (err != EEXIST) {
            set_status("Save: mkdir dl16 failed (%s)", strerror(err));
            ESP_LOGW(TAG, "mkdir %s failed: errno=%d (%s)", BASE_DIR,
                     err, strerror(err));
            return false;
        }
    }

    for (uint32_t seq = 0; seq < STORAGE_DIR_MAX; seq++) {
        snprintf(dir, cap, "%s/cap%05" PRIu32, BASE_DIR, seq);
        if (mkdir(dir, 0777) == 0) {
            *seq_out = seq;
            return true;
        }
        int err = errno;
        if (err != EEXIST) {
            set_status("Save: mkdir cap%05" PRIu32 " failed (%s)", seq,
                       strerror(err));
            ESP_LOGW(TAG, "mkdir %s failed: errno=%d (%s)", dir, err,
                     strerror(err));
            return false;
        }
    }
    set_status("Save: no capture directory available");
    return false;
}

static bool copy_channel(const capture_snapshot_t *snap, int ch,
                         uint8_t **data_out, size_t *len_out)
{
    const size_t len = snap->chan_bytes[ch];
    *data_out = NULL;
    *len_out = len;
    if (len == 0) {
        return true;
    }

    uint8_t *copy = heap_caps_malloc(len,
                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (copy == NULL) {
        copy = heap_caps_malloc(len, MALLOC_CAP_8BIT);
    }
    if (copy == NULL) {
        set_status("Save: no memory for ch%02d", ch);
        ESP_LOGW(TAG, "channel copy allocation failed: ch=%d bytes=%u",
                 ch, (unsigned)len);
        return false;
    }

    capture_store_t *s = capture_store_lock();
    bool ok = s != NULL && s->valid &&
              s->generation == snap->generation &&
              s->chan_bytes[ch] == len && s->chan[ch] != NULL;
    if (ok) {
        memcpy(copy, s->chan[ch], len);
    }
    if (s != NULL) {
        capture_store_unlock();
    }
    if (!ok) {
        heap_caps_free(copy);
        set_status("Save: capture changed while saving");
        ESP_LOGW(TAG, "capture changed while copying ch%d", ch);
        return false;
    }
    *data_out = copy;
    return true;
}

static int write_all_file(const char *path, const void *data, size_t len,
                          size_t *written_out)
{
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0) {
        *written_out = 0;
        return errno;
    }

    const uint8_t *p = data;
    size_t written = 0;
    int saved_errno = 0;
    while (written < len) {
        ssize_t n = write(fd, p + written, len - written);
        if (n < 0) {
            saved_errno = errno;
            break;
        }
        if (n == 0) {
            saved_errno = EIO;
            break;
        }
        written += (size_t)n;
    }
    if (saved_errno == 0 && fsync(fd) != 0) {
        saved_errno = errno;
    }
    if (close(fd) != 0 && saved_errno == 0) {
        saved_errno = errno;
    }
    *written_out = written;
    return saved_errno;
}

static bool meta_append(char *buf, size_t cap, size_t *off,
                        const char *fmt, ...)
{
    if (*off >= cap) {
        return false;
    }
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + *off, cap - *off, fmt, ap);
    va_end(ap);
    if (n < 0 || *off + (size_t)n >= cap) {
        return false;
    }
    *off += (size_t)n;
    return true;
}

static bool write_channel_file(const char *dir, int ch,
                               const uint8_t *data, size_t len)
{
    char path[STORAGE_DIR_LEN];
    snprintf(path, sizeof(path), "%s/ch%02d.bin", dir, ch);
    size_t written = 0;
    int err = write_all_file(path, data, len, &written);
    if (err != 0) {
        set_status("Save: ch%02d.bin failed (%s)", ch, strerror(err));
        ESP_LOGW(TAG, "write %s failed: written=%u/%u errno=%d (%s)",
                 path, (unsigned)written, (unsigned)len, err,
                 strerror(err));
        return false;
    }
    return true;
}

static bool write_metadata(const char *dir, const capture_snapshot_t *snap,
                           uint64_t data_bytes)
{
    char path[STORAGE_DIR_LEN];
    snprintf(path, sizeof(path), "%s/meta.json", dir);

    const int64_t uptime_ms = esp_timer_get_time() / 1000;
    const time_t now = time(NULL);
    char iso[32] = {0};
    bool have_iso = false;
    if (now >= (time_t)1700000000) {
        struct tm tm_utc;
        if (gmtime_r(&now, &tm_utc) != NULL) {
            have_iso = strftime(iso, sizeof(iso),
                                "%Y-%m-%dT%H:%M:%SZ", &tm_utc) > 0;
        }
    }

    char meta[4096];
    size_t off = 0;
    bool ok = true;
    ok &= meta_append(meta, sizeof(meta), &off, "{\n");
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"format\": \"tab5-dl16-raw-v1\",\n");
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"device\": \"ALIENTEK DL16\",\n");
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"source\": \"buffer-rle\",\n");
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"encoding\": \"bitpacked-u8-lsb-first\",\n");
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"rate_mhz\": %" PRIu32 ",\n", snap->rate_mhz);
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"sample_rate_hz\": %" PRIu64 ",\n",
                      (uint64_t)snap->rate_mhz * 1000000ULL);
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"depth_request\": %" PRIu32 ",\n",
                      snap->depth_request);
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"samples\": %" PRIu32 ",\n", snap->samples);
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"threshold_v\": %.1f,\n", snap->threshold_v);
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"selftest\": %s,\n",
                      snap->selftest ? "true" : "false");
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"complete\": %s,\n",
                      snap->complete ? "true" : "false");
    ok &= meta_append(meta, sizeof(meta), &off, "  \"time\": {\n");
    ok &= meta_append(meta, sizeof(meta), &off,
                      "    \"unix\": %lld,\n", (long long)now);
    if (have_iso) {
        ok &= meta_append(meta, sizeof(meta), &off,
                          "    \"iso8601_utc\": \"%s\",\n", iso);
    } else {
        ok &= meta_append(meta, sizeof(meta), &off,
                          "    \"iso8601_utc\": null,\n");
    }
    ok &= meta_append(meta, sizeof(meta), &off,
                      "    \"captured_uptime_ms\": %" PRId64 ",\n",
                      snap->captured_uptime_ms);
    ok &= meta_append(meta, sizeof(meta), &off,
                      "    \"saved_uptime_ms\": %" PRId64 "\n",
                      uptime_ms);
    ok &= meta_append(meta, sizeof(meta), &off, "  },\n");
    ok &= meta_append(meta, sizeof(meta), &off,
                      "  \"data_bytes\": %" PRIu64 ",\n", data_bytes);
    ok &= meta_append(meta, sizeof(meta), &off, "  \"channels\": [\n");
    for (int ch = 0; ch < ATK_CHANNELS && ok; ch++) {
        ok = meta_append(meta, sizeof(meta), &off,
                         "    {\"index\": %d, \"file\": \"ch%02d.bin\", "
                         "\"bytes\": %u, \"samples\": %u}%s\n",
                         ch, ch, (unsigned)snap->chan_bytes[ch],
                         (unsigned)(snap->chan_bytes[ch] * 8),
                         ch + 1 == ATK_CHANNELS ? "" : ",");
    }
    ok &= meta_append(meta, sizeof(meta), &off, "  ]\n");
    ok &= meta_append(meta, sizeof(meta), &off, "}\n");
    if (!ok) {
        set_status("Save: metadata too large");
        ESP_LOGW(TAG, "metadata buffer overflow");
        return false;
    }

    size_t written = 0;
    int err = write_all_file(path, meta, off, &written);
    if (err != 0) {
        set_status("Save: meta.json failed (%s)", strerror(err));
        ESP_LOGW(TAG, "write %s failed: written=%u/%u errno=%d (%s)",
                 path, (unsigned)written, (unsigned)off, err,
                 strerror(err));
        return false;
    }
    return true;
}

static void cleanup_capture_dir(const char *dir)
{
    char path[STORAGE_DIR_LEN];
    snprintf(path, sizeof(path), "%s/meta.json", dir);
    (void)remove(path);
    for (int ch = 0; ch < ATK_CHANNELS; ch++) {
        snprintf(path, sizeof(path), "%s/ch%02d.bin", dir, ch);
        (void)remove(path);
    }
    (void)rmdir(dir);
}

static void save_task(void *arg)
{
    (void)arg;
    char dir[STORAGE_DIR_LEN] = {0};
    bool have_dir = false;

    capture_snapshot_t snap;
    if (!read_snapshot(&snap)) {
        set_status("Save: no capture");
        goto out;
    }

    esp_err_t err = ensure_sdcard();
    if (err != ESP_OK) {
        set_status("Save: microSD mount failed (%s)",
                   esp_err_to_name(err));
        ESP_LOGW(TAG, "microSD mount failed: %s", esp_err_to_name(err));
        goto out;
    }

    uint32_t seq = 0;
    if (!make_capture_dir(dir, sizeof(dir), &seq)) {
        goto out;
    }
    have_dir = true;

    uint64_t data_bytes = 0;
    bool ok = true;
    for (int ch = 0; ch < ATK_CHANNELS; ch++) {
        set_status("Save: copying ch%02d (%d/%d)", ch, ch + 1,
                   ATK_CHANNELS);
        uint8_t *copy = NULL;
        size_t len = 0;
        if (!copy_channel(&snap, ch, &copy, &len)) {
            ok = false;
            break;
        }
        set_status("Save: writing ch%02d (%d/%d)", ch, ch + 1,
                   ATK_CHANNELS);
        ok = write_channel_file(dir, ch, copy, len);
        heap_caps_free(copy);
        if (!ok) {
            break;
        }
        data_bytes += len;
    }
    if (ok && !snapshot_unchanged(&snap)) {
        set_status("Save: capture changed while saving");
        ok = false;
    }
    if (ok) {
        set_status("Save: writing meta.json");
        ok = write_metadata(dir, &snap, data_bytes);
    }

    if (ok) {
        set_status("Saved cap%05" PRIu32 " (%" PRIu64 " bytes)", seq,
                   data_bytes);
        ESP_LOGI(TAG, "saved capture to %s (%" PRIu64 " bytes)", dir,
                 data_bytes);
    } else if (have_dir) {
        cleanup_capture_dir(dir);
    }

out:
    s_busy = false;
    vTaskDelete(NULL);
}

void capture_storage_init(void)
{
    if (s_status_mutex == NULL) {
        s_status_mutex = xSemaphoreCreateMutex();
    }
    s_busy = false;
    s_started = true;
    set_status("Save: ready");
}

bool capture_storage_busy(void)
{
    return s_busy;
}

void capture_storage_status(char *buf, size_t cap)
{
    if (buf == NULL || cap == 0) {
        return;
    }
    if (s_status_mutex == NULL) {
        snprintf(buf, cap, "Save: not initialised");
        return;
    }
    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    snprintf(buf, cap, "%s", s_status);
    xSemaphoreGive(s_status_mutex);
}

esp_err_t capture_storage_request_save(void)
{
    if (!s_started || s_status_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_busy) {
        return ESP_ERR_INVALID_STATE;
    }
    if (capture_engine_state() == CAP_STATE_RUNNING) {
        set_status("Save: wait for capture");
        return ESP_ERR_INVALID_STATE;
    }
    capture_snapshot_t snap;
    if (!read_snapshot(&snap)) {
        set_status("Save: no capture");
        return ESP_ERR_INVALID_STATE;
    }

    s_busy = true;
    set_status("Save: mounting microSD...");
    if (xTaskCreate(save_task, "cap_save", STORAGE_TASK_STACK, NULL,
                    STORAGE_TASK_PRIO, NULL) != pdTRUE) {
        s_busy = false;
        set_status("Save: no memory");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
