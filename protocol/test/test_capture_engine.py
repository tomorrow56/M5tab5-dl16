import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
STUBS = r"""
#ifndef HOST_STUBS_H
#define HOST_STUBS_H
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdarg.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM 1
#define ESP_ERR_INVALID_STATE 2
#define ESP_ERR_TIMEOUT 3
#define ESP_ERR_INVALID_SIZE 4
#define ESP_ERR_NOT_FOUND 5
#define ESP_ERR_INVALID_ARG 6
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(n) (n)
typedef int BaseType_t;
typedef unsigned TickType_t;
typedef void *SemaphoreHandle_t;
typedef void *TaskHandle_t;
static inline int xSemaphoreTake(void *p, unsigned t) {(void)p;(void)t;return 1;}
static inline int xSemaphoreGive(void *p) {(void)p;return 1;}
static inline void *xSemaphoreCreateMutex(void) {return (void *)1;}
static inline int xTaskCreate(void (*f)(void *), const char *n,
    unsigned s, void *a, unsigned p, TaskHandle_t *h)
{(void)f;(void)n;(void)s;(void)a;(void)p;if(h)*h=(void *)1;return 1;}
static inline unsigned ulTaskNotifyTake(int c, unsigned t)
{(void)c;(void)t;return 0;}
static inline void xTaskNotifyGive(void *t) {(void)t;}
static inline void *heap_caps_malloc(size_t n, unsigned c)
{(void)c;return malloc(n);}
static inline void *heap_caps_calloc(size_t n, size_t s, unsigned c)
{(void)c;return calloc(n,s);}
static inline void *heap_caps_realloc(void *p, size_t n, unsigned c)
{(void)c;return realloc(p,n);}
#define heap_caps_free free
static inline const char *esp_err_to_name(int e) {(void)e;return "mock";}
int64_t esp_timer_get_time(void);
static inline void host_log(const char *tag, const char *format, ...)
{(void)tag;(void)format;}
#define ESP_LOGI host_log
#define ESP_LOGW host_log
#define ESP_LOGE host_log
#define ESP_LOGD host_log
#endif
"""
HARNESS = r"""
#include <stdio.h>
#include <string.h>
#include "capture_engine.c"

static int64_t clock_us;
static unsigned reads;
static unsigned stop_at;
static bool continuous;
static bool triggered;
static unsigned stop_writes;
static bool cancel_on_wake;
static bool data_sent;
static bool successful_capture;
static bool stale_complete;

int64_t esp_timer_get_time(void) {return clock_us;}
bool dl16_usb_connected(void) {return true;}
esp_err_t dl16_usb_write(const uint8_t *data, size_t len, uint32_t timeout)
{
    (void)timeout;
    if (len == ATK_BLOCK_SIZE) {
        uint8_t plain[ATK_BLOCK_SIZE];
        assert(atk_deinterleave(data, plain, len) == 0);
        if (plain[9] == ATK_CMD_SIMPLE_TRIGGER) triggered = true;
        if (plain[9] == ATK_CMD_STOP) {
            assert(triggered);
            ++stop_writes;
        }
    } else if (cancel_on_wake) {
        capture_engine_request_stop();
    }
    return ESP_OK;
}
esp_err_t dl16_usb_read(uint8_t *buf, size_t cap, size_t *len, uint32_t timeout)
{
    assert(++reads < 2000);
    if (stop_at != 0 && reads == stop_at) capture_engine_request_stop();
    if (continuous) {
        clock_us += 1000;
        *len = 0;
        return ESP_OK;
    }
    if (triggered && successful_capture && stale_complete) {
        const uint8_t complete[] = {0x0a, 6, 0, 0, 0, 0x0b};
        memcpy(buf, complete, sizeof(complete));
        *len = sizeof(complete);
        stale_complete = false;
        clock_us += 1000;
        return ESP_OK;
    }
    if (triggered && successful_capture && !data_sent) {
        size_t n = 0;
        for (unsigned ch = 0; ch < ATK_CHANNELS; ++ch) {
            const uint8_t frame[] = {0x0a, 1, 3, 0, (uint8_t)ch, 0x55, 1, 0, 0x0b};
            assert(n + sizeof(frame) <= cap);
            memcpy(buf + n, frame, sizeof(frame));
            n += sizeof(frame);
        }
        *len = n;
        clock_us += 1000;
        data_sent = true;
        return ESP_OK;
    }
    clock_us += (int64_t)timeout * 1000;
    *len = 0;
    return ESP_ERR_TIMEOUT;
}
void capture_store_publish(atk_capture_t *cap, uint32_t rate, uint32_t depth,
                           double threshold, bool selftest)
{(void)cap;(void)rate;(void)depth;(void)threshold;(void)selftest;}
capture_store_t *capture_store_lock(void) {return NULL;}
void capture_store_unlock(void) {}
bool capture_store_stats(const capture_store_t *s, int ch, uint32_t start,
                         uint32_t count, capture_stats_t *out)
{(void)s;(void)ch;(void)start;(void)count;(void)out;return false;}

static void reset(void)
{
    clock_us = 0;
    reads = 0;
    stop_at = 0;
    continuous = false;
    triggered = false;
    stop_writes = 0;
    cancel_on_wake = false;
    data_sent = false;
    successful_capture = false;
    stale_complete = false;
    s_stop_requested = false;
    s_state = CAP_STATE_IDLE;
    s_pending_valid = false;
    s_task = (void *)1;
    s_mutex = (void *)1;
}
int main(void)
{
    reset();
    continuous = true;
    drain_records(50);
    assert(clock_us <= 1500000);
    assert(reads < 1500);
    reset();
    continuous = true;
    stop_at = 10;
    drain_records(50);
    assert(reads == 10);
    const capture_request_t req = {10, 8, 0.8, false};
    reset();
    s_stop_requested = true;
    run_capture(&req);
    assert(!triggered && s_state == CAP_STATE_DONE);
    reset();
    cancel_on_wake = true;
    run_capture(&req);
    assert(!triggered && s_state == CAP_STATE_DONE);
    reset();
    stop_at = 4;
    run_capture(&req);
    assert(s_stop_requested && s_state == CAP_STATE_DONE);
    assert(clock_us < 3000000);
    assert(stop_writes >= 1);
    reset();
    successful_capture = true;
    run_capture(&req);
    assert(triggered && data_sent);
    assert(stop_writes == 1);
    assert(s_state == CAP_STATE_DONE);
    reset();
    successful_capture = true;
    stale_complete = true;
    run_capture(&req);
    assert(triggered && data_sent && !stale_complete);
    assert(s_state == CAP_STATE_DONE);
    reset();
    assert(capture_engine_start(&req) == ESP_OK);
    assert(capture_engine_state() == CAP_STATE_RUNNING);
    capture_engine_request_stop();
    run_capture(&req);
    assert(!triggered && s_state == CAP_STATE_DONE);
    puts("Capture engine: bounded drain, preparation/receive/queued Stop and stop-at-depth passed");
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="tab5-capture-test-") as tmp:
        directory = Path(tmp)
        (directory / "host_stubs.h").write_text(STUBS)
        for name in ["esp_err.h", "esp_heap_caps.h", "esp_log.h", "esp_timer.h",
                     "freertos/FreeRTOS.h", "freertos/semphr.h", "freertos/task.h"]:
            header = directory / name
            header.parent.mkdir(parents=True, exist_ok=True)
            header.write_text('#include "host_stubs.h"\n')
        source = directory / "test.c"
        source.write_text(HARNESS)
        binary = directory / "test"
        subprocess.run([
            os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-g", f"-I{directory}",
            f"-I{ROOT / 'firmware/main'}", f"-I{ROOT / 'protocol'}",
            f"-I{ROOT / 'firmware/components/dl16_usb/include'}", str(source),
            str(ROOT / "protocol/atk_proto.c"), str(ROOT / "protocol/atk_crc.c"),
            str(ROOT / "protocol/atk_stream.c"), "-lm", "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)


if __name__ == "__main__":
    main()
