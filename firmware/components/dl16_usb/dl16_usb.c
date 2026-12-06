/*
 * dl16_usb.c - USB host client driver for the ALIENTEK DL16.
 * See dl16_usb.h for the design notes. Written against the public
 * ESP-IDF usb_host API and the Tab5 BSP; no vendor code is used.
 */
#include "dl16_usb.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_check.h"
#include "esp_log.h"

#include "usb/usb_host.h"
#include "usb/usb_types_ch9.h"

#include "bsp/m5stack_tab5.h"

#include "atk_proto.h" /* ATK_USB_VID / ATK_USB_PID / ATK_EP_IN / ATK_EP_OUT */

static const char *TAG = "dl16_usb";

#define DL16_NUM_IN_XFERS 3
#define DL16_OUT_XFER_SIZE 2048u /* one framed command block */
#define DL16_EVT_QUEUE_LEN 8
#define DL16_CLIENT_TASK_STACK 6144
#define DL16_CLIENT_TASK_PRIO 6

#define EVT_CONNECTED_BIT BIT0

typedef enum {
    EVT_NEW_DEV,
    EVT_DEV_GONE,
} dl16_evt_type_t;

typedef struct {
    dl16_evt_type_t type;
    uint8_t address;                 /* EVT_NEW_DEV */
    usb_device_handle_t dev_hdl;     /* EVT_DEV_GONE */
} dl16_evt_t;

typedef struct {
    usb_host_client_handle_t client;
    usb_device_handle_t dev;         /* claimed DL16, or NULL */
    volatile bool ready;             /* dev claimed, transfers live */
    uint8_t ep_in;
    uint8_t ep_out;
    uint16_t ep_in_mps;
    uint16_t ep_out_mps;

    QueueHandle_t evt_q;
    QueueHandle_t in_done_q;         /* completed usb_transfer_t* */
    EventGroupHandle_t events;
    SemaphoreHandle_t out_mutex;
    SemaphoreHandle_t out_done;
    usb_transfer_t *out_xfer;
    bool out_pending;
    usb_transfer_t *in_xfers[DL16_NUM_IN_XFERS];
    bool started;
} dl16_ctx_t;

static dl16_ctx_t s_ctx;

/* ------------------------------------------------------------------ */
/* Transfer completion callbacks (USB host library task context).     */
/* FromISR queue/semaphore variants are used so the callbacks are     */
/* safe regardless of the exact calling context.                      */
/* ------------------------------------------------------------------ */

static void in_xfer_cb(usb_transfer_t *transfer)
{
    BaseType_t woken = pdFALSE;
    /* Completed, cancelled and failed transfers are all handed to
     * the consumer/collector through the same queue; the status
     * field says which. */
    if (xQueueSendFromISR(s_ctx.in_done_q, &transfer, &woken) != pdTRUE) {
        ESP_EARLY_LOGW(TAG, "IN done queue full");
    }
    portYIELD_FROM_ISR(woken);
}

static void out_xfer_cb(usb_transfer_t *transfer)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_ctx.out_done, &woken);
    portYIELD_FROM_ISR(woken);
}

/* ------------------------------------------------------------------ */
/* Client event handling                                              */
/* ------------------------------------------------------------------ */

static void client_event_cb(const usb_host_client_event_msg_t *event_msg,
                            void *arg)
{
    dl16_evt_t evt = {0};
    switch (event_msg->event) {
    case USB_HOST_CLIENT_EVENT_NEW_DEV:
        evt.type = EVT_NEW_DEV;
        evt.address = event_msg->new_dev.address;
        break;
    case USB_HOST_CLIENT_EVENT_DEV_GONE:
        evt.type = EVT_DEV_GONE;
        evt.dev_hdl = event_msg->dev_gone.dev_hdl;
        break;
    default:
        return;
    }
    if (xQueueSend(s_ctx.evt_q, &evt, 0) != pdTRUE) {
        ESP_LOGW(TAG, "client event queue full");
    }
}

/*
 * Walk the active configuration descriptor and locate the bulk IN /
 * OUT endpoints of interface 0, alternate setting 0. Returns true
 * when both were found.
 */
static bool find_endpoints(const usb_config_desc_t *cfg, uint8_t *ep_in,
                           uint16_t *ep_in_mps, uint8_t *ep_out,
                           uint16_t *ep_out_mps)
{
    const uint8_t *p = (const uint8_t *)cfg;
    const uint8_t *end = p + cfg->wTotalLength;
    bool in_target_intf = false;
    bool found_in = false, found_out = false;

    while (p + sizeof(usb_standard_desc_t) <= end) {
        const usb_standard_desc_t *hdr = (const usb_standard_desc_t *)p;
        if (hdr->bLength == 0 || p + hdr->bLength > end) {
            break;
        }
        if (hdr->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
            const usb_intf_desc_t *intf = (const usb_intf_desc_t *)p;
            in_target_intf = (intf->bInterfaceNumber == 0 &&
                              intf->bAlternateSetting == 0);
        } else if (hdr->bDescriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT &&
                   in_target_intf) {
            const usb_ep_desc_t *ep = (const usb_ep_desc_t *)p;
            if ((ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) ==
                USB_BM_ATTRIBUTES_XFER_BULK) {
                if (ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK) {
                    *ep_in = ep->bEndpointAddress;
                    *ep_in_mps = USB_EP_DESC_GET_MPS(ep);
                    found_in = true;
                } else {
                    *ep_out = ep->bEndpointAddress;
                    *ep_out_mps = USB_EP_DESC_GET_MPS(ep);
                    found_out = true;
                }
            }
        }
        p += hdr->bLength;
    }
    return found_in && found_out;
}

static void submit_in_xfer(usb_transfer_t *t)
{
    t->device_handle = s_ctx.dev;
    t->bEndpointAddress = s_ctx.ep_in;
    t->num_bytes = DL16_USB_RECORD_SIZE;
    t->callback = in_xfer_cb;
    t->context = NULL;
    t->timeout_ms = 0;
    esp_err_t err = usb_host_transfer_submit(t);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "IN submit failed: %s", esp_err_to_name(err));
    }
}

static void handle_dev_gone(usb_device_handle_t dev_hdl);

static void handle_new_dev(uint8_t address)
{
    if (s_ctx.dev != NULL && !s_ctx.ready) {
        handle_dev_gone(s_ctx.dev);
    }
    usb_device_handle_t dev = NULL;
    esp_err_t err = usb_host_device_open(s_ctx.client, address, &dev);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "device_open failed: %s", esp_err_to_name(err));
        return;
    }

    const usb_device_desc_t *dev_desc = NULL;
    ESP_ERROR_CHECK(usb_host_get_device_descriptor(dev, &dev_desc));
    if (dev_desc->idVendor != ATK_USB_VID ||
        dev_desc->idProduct != ATK_USB_PID) {
        ESP_LOGI(TAG, "ignoring USB device %04x:%04x (not a DL16)",
                 dev_desc->idVendor, dev_desc->idProduct);
        usb_host_device_close(s_ctx.client, dev);
        return;
    }
    if (s_ctx.dev != NULL) {
        ESP_LOGW(TAG, "a DL16 is already connected; ignoring second one");
        usb_host_device_close(s_ctx.client, dev);
        return;
    }

    const usb_config_desc_t *cfg = NULL;
    ESP_ERROR_CHECK(usb_host_get_active_config_descriptor(dev, &cfg));
    uint8_t ep_in = 0, ep_out = 0;
    uint16_t ep_in_mps = 0, ep_out_mps = 0;
    if (!find_endpoints(cfg, &ep_in, &ep_in_mps, &ep_out, &ep_out_mps)) {
        ESP_LOGE(TAG, "DL16 bulk endpoints not found in config descriptor");
        usb_host_device_close(s_ctx.client, dev);
        return;
    }
    if (ep_in != ATK_EP_IN || ep_out != ATK_EP_OUT) {
        ESP_LOGW(TAG, "unexpected endpoints IN=0x%02x OUT=0x%02x "
                      "(expected 0x%02x/0x%02x); using descriptor values",
                 ep_in, ep_out, ATK_EP_IN, ATK_EP_OUT);
    }

    err = usb_host_interface_claim(s_ctx.client, dev, 0, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "interface_claim failed: %s", esp_err_to_name(err));
        usb_host_device_close(s_ctx.client, dev);
        return;
    }

    s_ctx.dev = dev;
    s_ctx.ep_in = ep_in;
    s_ctx.ep_out = ep_out;
    s_ctx.ep_in_mps = ep_in_mps;
    s_ctx.ep_out_mps = ep_out_mps;

    /* Allocate the transfer pipeline. */
    ESP_ERROR_CHECK(usb_host_transfer_alloc(DL16_OUT_XFER_SIZE, 0,
                                            &s_ctx.out_xfer));
    for (int i = 0; i < DL16_NUM_IN_XFERS; i++) {
        ESP_ERROR_CHECK(usb_host_transfer_alloc(DL16_USB_RECORD_SIZE, 0,
                                                &s_ctx.in_xfers[i]));
    }

    s_ctx.ready = true;
    for (int i = 0; i < DL16_NUM_IN_XFERS; i++) {
        submit_in_xfer(s_ctx.in_xfers[i]);
    }
    xEventGroupSetBits(s_ctx.events, EVT_CONNECTED_BIT);
    ESP_LOGI(TAG, "DL16 connected: EP IN 0x%02x (MPS %u), EP OUT 0x%02x "
                  "(MPS %u)",
             ep_in, ep_in_mps, ep_out, ep_out_mps);
}

static void handle_dev_gone(usb_device_handle_t dev_hdl)
{
    if (dev_hdl != s_ctx.dev) {
        return; /* not the device we claimed */
    }
    ESP_LOGW(TAG, "DL16 disconnected");
    s_ctx.ready = false;
    xEventGroupClearBits(s_ctx.events, EVT_CONNECTED_BIT);

    /* Collect completed/cancelled IN transfers from the done queue.
     * A transfer currently checked out by dl16_usb_read() is freed by
     * that function itself when it notices the disconnect, so simply
     * drain whatever arrives within a grace period. */
    usb_transfer_t *t;
    int collected = 0;
    while (collected < DL16_NUM_IN_XFERS &&
           xQueueReceive(s_ctx.in_done_q, &t, pdMS_TO_TICKS(500)) == pdTRUE) {
        usb_host_transfer_free(t);
        collected++;
    }

    /* Free the OUT transfer once no write is in flight. */
    if (xSemaphoreTake(s_ctx.out_mutex, pdMS_TO_TICKS(2000)) != pdTRUE) {
        ESP_LOGW(TAG, "OUT cleanup deferred: writer still active");
        return;
    }
    if (s_ctx.out_pending) {
        if (xSemaphoreTake(s_ctx.out_done, pdMS_TO_TICKS(2000)) != pdTRUE) {
            ESP_LOGW(TAG, "OUT cleanup deferred: cancellation still pending");
            xSemaphoreGive(s_ctx.out_mutex);
            return;
        }
        s_ctx.out_pending = false;
    }
    if (s_ctx.out_xfer != NULL) {
        usb_host_transfer_free(s_ctx.out_xfer);
        s_ctx.out_xfer = NULL;
    }
    xSemaphoreGive(s_ctx.out_mutex);

    for (int i = 0; i < DL16_NUM_IN_XFERS; i++) {
        s_ctx.in_xfers[i] = NULL;
    }
    usb_host_interface_release(s_ctx.client, s_ctx.dev, 0);
    usb_host_device_close(s_ctx.client, s_ctx.dev);
    s_ctx.dev = NULL;
}

static void dl16_client_events_task(void *arg)
{
    (void)arg;
    while (1) {
        ESP_ERROR_CHECK(usb_host_client_handle_events(s_ctx.client,
                                                      portMAX_DELAY));
    }
}

static void dl16_client_task(void *arg)
{
    dl16_evt_t evt;
    while (1) {
        if (xQueueReceive(s_ctx.evt_q, &evt, portMAX_DELAY) == pdTRUE) {
            switch (evt.type) {
            case EVT_NEW_DEV:
                handle_new_dev(evt.address);
                break;
            case EVT_DEV_GONE:
                handle_dev_gone(evt.dev_hdl);
                break;
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Public API                                                         */
/* ------------------------------------------------------------------ */

esp_err_t dl16_usb_init(void)
{
    if (s_ctx.started) {
        return ESP_ERR_INVALID_STATE;
    }

    s_ctx.evt_q = xQueueCreate(DL16_EVT_QUEUE_LEN, sizeof(dl16_evt_t));
    s_ctx.in_done_q = xQueueCreate(DL16_NUM_IN_XFERS + 1,
                                   sizeof(usb_transfer_t *));
    s_ctx.events = xEventGroupCreate();
    s_ctx.out_mutex = xSemaphoreCreateMutex();
    s_ctx.out_done = xSemaphoreCreateBinary();
    if (!s_ctx.evt_q || !s_ctx.in_done_q || !s_ctx.events ||
        !s_ctx.out_mutex || !s_ctx.out_done) {
        return ESP_ERR_NO_MEM;
    }

    /* Powers the USB-A connector (5 V via the board IO expander) and
     * installs the USB host library, per the Tab5 BSP. */
    esp_err_t err = bsp_usb_host_start(BSP_USB_HOST_POWER_MODE_USB_DEV,
                                       true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bsp_usb_host_start failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    const usb_host_client_config_t client_config = {
        .is_synchronous = false,
        .max_num_event_msg = DL16_EVT_QUEUE_LEN,
        .async = {
            .client_event_callback = client_event_cb,
            .callback_arg = NULL,
        },
    };
    err = usb_host_client_register(&client_config, &s_ctx.client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_client_register failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    if (xTaskCreate(dl16_client_events_task, "dl16_events",
                    DL16_CLIENT_TASK_STACK, NULL,
                    DL16_CLIENT_TASK_PRIO, NULL) != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(dl16_client_task, "dl16_client",
                    DL16_CLIENT_TASK_STACK, NULL,
                    DL16_CLIENT_TASK_PRIO, NULL) != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }

    s_ctx.started = true;
    ESP_LOGI(TAG, "USB host ready; waiting for DL16 (%04x:%04x)",
             ATK_USB_VID, ATK_USB_PID);
    return ESP_OK;
}

bool dl16_usb_connected(void)
{
    return s_ctx.started &&
           (xEventGroupGetBits(s_ctx.events) & EVT_CONNECTED_BIT) != 0;
}

esp_err_t dl16_usb_write(const uint8_t *data, size_t len,
                         uint32_t timeout_ms)
{
    if (!s_ctx.ready || s_ctx.out_xfer == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (len > DL16_OUT_XFER_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (xSemaphoreTake(s_ctx.out_mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t ret = ESP_FAIL;
    if (!s_ctx.ready || s_ctx.out_xfer == NULL) {
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }

    if (s_ctx.out_pending) {
        if (xSemaphoreTake(s_ctx.out_done, 0) != pdTRUE) {
            ret = ESP_ERR_TIMEOUT;
            goto out;
        }
        s_ctx.out_pending = false;
    }
    usb_transfer_t *t = s_ctx.out_xfer;
    memcpy(t->data_buffer, data, len);
    t->device_handle = s_ctx.dev;
    t->bEndpointAddress = s_ctx.ep_out;
    t->num_bytes = len;
    t->callback = out_xfer_cb;
    t->context = NULL;
    t->timeout_ms = 0;

    /* Drain any stale completion, then submit. */
    xSemaphoreTake(s_ctx.out_done, 0);
    esp_err_t err = usb_host_transfer_submit(t);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OUT submit failed: %s", esp_err_to_name(err));
        ret = ESP_FAIL;
        goto out;
    }

    /* Bound the completion wait. A timed-out transfer retains ownership
     * of its buffer until its callback arrives; subsequent writes must
     * collect that completion before reusing the transfer. */
    s_ctx.out_pending = true;
    if (xSemaphoreTake(s_ctx.out_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        ESP_LOGW(TAG, "OUT transfer exceeded %u ms; reconnect DL16 if needed",
                 (unsigned)timeout_ms);
        if (!s_ctx.ready) {
            /* Device gone and transfer still not complete after the
             * timeout: bail out; the completion callback will give
             * the semaphore later and be drained by the next write. */
            ret = ESP_ERR_INVALID_STATE;
        } else {
            ret = ESP_ERR_TIMEOUT;
        }
        goto out;
    }
    s_ctx.out_pending = false;
    if (t->status == USB_TRANSFER_STATUS_COMPLETED) {
        ret = ESP_OK;
    } else {
        ESP_LOGW(TAG, "OUT transfer status %d", t->status);
        ret = ESP_FAIL;
    }
out:
    xSemaphoreGive(s_ctx.out_mutex);
    return ret;
}

esp_err_t dl16_usb_read(uint8_t *buf, size_t cap, size_t *out_len,
                        uint32_t timeout_ms)
{
    if (out_len) {
        *out_len = 0;
    }
    if (!s_ctx.ready) {
        return ESP_ERR_INVALID_STATE;
    }
    usb_transfer_t *t = NULL;
    if (xQueueReceive(s_ctx.in_done_q, &t, pdMS_TO_TICKS(timeout_ms)) !=
        pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t ret;
    if (t->status != USB_TRANSFER_STATUS_COMPLETED) {
        ESP_LOGW(TAG, "IN transfer status %d", t->status);
        ret = ESP_FAIL;
    } else {
        size_t n = t->actual_num_bytes > 0 ? (size_t)t->actual_num_bytes : 0;
        if (n > cap) {
            ESP_LOGE(TAG, "record of %u bytes exceeds caller buffer %u",
                     (unsigned)n, (unsigned)cap);
            n = cap;
            ret = ESP_ERR_INVALID_SIZE;
        } else {
            ret = ESP_OK;
        }
        memcpy(buf, t->data_buffer, n);
        if (out_len) {
            *out_len = n;
        }
    }

    /* Recycle the transfer: resubmit while connected; after a
     * disconnect, free it here (the disconnect handler drains the
     * rest from the queue and deliberately does not wait for
     * checked-out transfers). */
    if (s_ctx.ready) {
        submit_in_xfer(t);
    } else {
        usb_host_transfer_free(t);
    }
    return ret;
}
