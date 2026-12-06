/*
 * tab5_dl16 - Tab5 as a display/operation terminal for the ALIENTEK
 * DL16 logic analyzer (see DESIGN.md).
 *
 * Phase 4 scope: the app boots into the LVGL waveform UI. The
 * capture engine (capture_engine.c) runs DL16 captures on request
 * from the UI - a normal Run with the panel's rate/depth/threshold
 * settings, or the Self-test action (DL16 PWM0 at 1 kHz jumpered
 * back into CH0, captured at 1 MHz / depth 400,000, Buffer + RLE,
 * CH0 validated on screen). Captures are published to the capture
 * store (capture_store.c) and rendered by the UI (ui.c); the Save
 * action exports the latest capture to microSD via capture_storage.c.
 * With no DL16 connected the UI simply shows a waiting-for-device
 * status.
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include "bsp/m5stack_tab5.h"
#include "lvgl.h"

#include "capture_engine.h"
#include "capture_storage.h"
#include "capture_store.h"
#include "dl16_usb.h"
#include "ui.h"

static const char *TAG = "tab5_dl16";

void app_main(void)
{
    ESP_LOGI(TAG, "Tab5 x DL16 terminal (Phase 4: waveform + microSD)");
    ESP_LOGI(TAG, "PSRAM free: %u bytes",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    ESP_ERROR_CHECK(dl16_usb_init());

    capture_store_init();
    capture_storage_init();
    ESP_ERROR_CHECK(capture_engine_init());

    lv_display_t *disp = bsp_display_start();
    if (disp == NULL) {
        ESP_LOGE(TAG, "display start failed; UI unavailable");
        return;
    }
    /* The Tab5 panel is natively portrait; the UI is landscape. */
    bsp_display_rotate(disp, LV_DISPLAY_ROTATION_90);
    bsp_display_backlight_on();

    if (bsp_display_lock(0)) {
        ui_init(disp);
        bsp_display_unlock();
    } else {
        ESP_LOGE(TAG, "could not lock the display for UI init");
    }
    ESP_LOGI(TAG, "boot complete; UI is live");
}
