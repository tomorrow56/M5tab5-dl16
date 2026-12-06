/*
 * capture_storage.h - microSD export for the most recent DL16 capture.
 *
 * Phase 4 storage: each save creates /sdcard/dl16/capNNNNN containing
 * ch00.bin ... ch15.bin (the same bit-packed bytes returned by DL16)
 * and meta.json with rate/depth/threshold/timestamp information.
 * Filenames stay within FAT 8.3 limits because this project builds
 * FatFS without long filename support.
 *
 * Clean-room code (project-original).
 */
#ifndef CAPTURE_STORAGE_H
#define CAPTURE_STORAGE_H

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialise the asynchronous storage worker state. Call once at boot. */
void capture_storage_init(void);

/* True while a save task is mounted/writing. */
bool capture_storage_busy(void);

/* Copy the current short human-readable status into buf. */
void capture_storage_status(char *buf, size_t cap);

/*
 * Queue a save of the latest capture. Returns ESP_ERR_INVALID_STATE
 * when a save/capture is already running or no capture exists.
 */
esp_err_t capture_storage_request_save(void);

#ifdef __cplusplus
}
#endif

#endif /* CAPTURE_STORAGE_H */
