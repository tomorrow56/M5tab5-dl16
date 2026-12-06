import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
PRELUDE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_STATE 1
#define ESP_ERR_INVALID_SIZE 2
#define ESP_ERR_TIMEOUT 3
#define USB_TRANSFER_STATUS_COMPLETED 0
#define DL16_OUT_XFER_SIZE 2048u
#define pdTRUE 1
#define pdMS_TO_TICKS(n) (n)
typedef struct { unsigned tokens; bool mutex; } semaphore_t;
struct transfer;
typedef struct {
    uint8_t data_buffer[2048];
    void *device_handle;
    unsigned bEndpointAddress;
    size_t num_bytes;
    void (*callback)(struct transfer *);
    void *context;
    uint32_t timeout_ms;
    int status;
} usb_transfer_t;
static struct {
    bool ready;
    bool out_pending;
    usb_transfer_t *out_xfer;
    semaphore_t *out_mutex;
    semaphore_t *out_done;
    void *dev;
    unsigned ep_out;
} s_ctx;
static unsigned elapsed;
static unsigned submits;
static bool complete_immediately;
static bool complete_on_wait;
static bool disconnect_on_wait;
static bool submit_failure;
static int completion_status;
static int xSemaphoreTake(semaphore_t *sem, unsigned timeout)
{
    if (sem->tokens != 0u) {
        --sem->tokens;
        return pdTRUE;
    }
    assert(!sem->mutex);
    elapsed += timeout;
    if (timeout != 0u && disconnect_on_wait) s_ctx.ready = false;
    if (timeout != 0u && complete_on_wait) {
        s_ctx.out_xfer->status = completion_status;
        return pdTRUE;
    }
    return 0;
}
static void xSemaphoreGive(semaphore_t *sem)
{
    assert(sem->tokens == 0);
    ++sem->tokens;
}
static int usb_host_transfer_submit(usb_transfer_t *transfer)
{
    ++submits;
    if (submit_failure) return ESP_FAIL;
    if (complete_immediately) {
        transfer->status = completion_status;
        xSemaphoreGive(s_ctx.out_done);
    }
    return ESP_OK;
}
static void out_xfer_cb(struct transfer *transfer) {(void)transfer;}
static const char *esp_err_to_name(int err) {(void)err;return "mock";}
static void host_log(const char *tag, const char *fmt, ...)
{(void)tag;(void)fmt;}
#define ESP_LOGE host_log
#define ESP_LOGW host_log
static const char *TAG = "usb_write_test";
"""
TESTS = r"""
static void reset(void)
{
    static semaphore_t mutex;
    static semaphore_t done;
    static usb_transfer_t transfer;
    mutex = (semaphore_t){1, true};
    done = (semaphore_t){0, false};
    memset(&transfer, 0, sizeof(transfer));
    s_ctx.ready = true;
    s_ctx.out_pending = false;
    s_ctx.out_mutex = &mutex;
    s_ctx.out_done = &done;
    s_ctx.out_xfer = &transfer;
    s_ctx.dev = (void *)1;
    s_ctx.ep_out = 2;
    elapsed = 0;
    submits = 0;
    complete_immediately = false;
    complete_on_wait = false;
    disconnect_on_wait = false;
    submit_failure = false;
    completion_status = USB_TRANSFER_STATUS_COMPLETED;
}
int main(void)
{
    const uint8_t first[] = {0x11, 0x22};
    const uint8_t second[] = {0x33, 0x44};
    reset();
    assert(dl16_usb_write(first, sizeof(first), 2000) == ESP_ERR_TIMEOUT);
    assert(elapsed == 2000 && submits == 1 && s_ctx.out_pending);
    assert(dl16_usb_write(second, sizeof(second), 2000) == ESP_ERR_TIMEOUT);
    assert(elapsed == 2000 && submits == 1 && s_ctx.out_pending);
    assert(memcmp(s_ctx.out_xfer->data_buffer, first, sizeof(first)) == 0);
    xSemaphoreGive(s_ctx.out_done);
    complete_immediately = true;
    assert(dl16_usb_write(second, sizeof(second), 2000) == ESP_OK);
    assert(submits == 2 && !s_ctx.out_pending);
    assert(memcmp(s_ctx.out_xfer->data_buffer, second, sizeof(second)) == 0);
    reset();
    complete_on_wait = true;
    assert(dl16_usb_write(first, sizeof(first), 2000) == ESP_OK);
    assert(!s_ctx.out_pending);
    reset();
    complete_on_wait = true;
    completion_status = 99;
    assert(dl16_usb_write(first, sizeof(first), 2000) == ESP_FAIL);
    assert(!s_ctx.out_pending);
    reset();
    submit_failure = true;
    assert(dl16_usb_write(first, sizeof(first), 2000) == ESP_FAIL);
    assert(!s_ctx.out_pending);
    reset();
    disconnect_on_wait = true;
    assert(dl16_usb_write(first, sizeof(first), 2000) == ESP_ERR_INVALID_STATE);
    assert(s_ctx.out_pending && elapsed == 2000);
    assert(dl16_usb_write(second, sizeof(second), 2000) == ESP_ERR_INVALID_STATE);
    assert(submits == 1);
    reset();
    assert(dl16_usb_write(first, 2049, 2000) == ESP_ERR_INVALID_SIZE);
    assert(submits == 0);
    puts("USB write: bounded timeout, pending-buffer ownership, late completion and disconnect passed");
    return 0;
}
"""


def main():
    source = (ROOT / "firmware/components/dl16_usb/dl16_usb.c").read_text()
    start = source.index("esp_err_t dl16_usb_write(")
    end = source.index("esp_err_t dl16_usb_read(", start)
    with tempfile.TemporaryDirectory(prefix="tab5-usb-write-test-") as tmp:
        path = Path(tmp)
        test = path / "test.c"
        test.write_text(PRELUDE + source[start:end] + TESTS)
        binary = path / "test"
        subprocess.run([
            os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", str(test), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True, timeout=5)


if __name__ == "__main__":
    main()
