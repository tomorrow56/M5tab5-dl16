#ifndef USB_PD_DECODE_H
#define USB_PD_DECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define USB_PD_MIN_SAMPLE_RATE 3000000u
#define USB_PD_MAX_PAYLOAD 262u

typedef enum {
    USB_PD_SOP,
    USB_PD_SOP_PRIME,
    USB_PD_SOP_DOUBLE_PRIME,
    USB_PD_SOP_PRIME_DEBUG,
    USB_PD_SOP_DOUBLE_PRIME_DEBUG,
    USB_PD_HARD_RESET,
    USB_PD_CABLE_RESET,
} usb_pd_ordered_set_t;

typedef enum {
    USB_PD_OK,
    USB_PD_BAD_CRC,
    USB_PD_BAD_SYMBOL,
    USB_PD_BAD_TIMING,
    USB_PD_TRUNCATED,
    USB_PD_BAD_LENGTH,
    USB_PD_BAD_EOP,
} usb_pd_status_t;

typedef struct {
    uint32_t start_sample;
    uint32_t end_sample;
    usb_pd_ordered_set_t ordered_set;
    usb_pd_status_t status;
    bool header_valid;
    uint16_t header;
    uint16_t payload_bytes;
    uint8_t payload[USB_PD_MAX_PAYLOAD];
    uint32_t crc_received;
    uint32_t crc_expected;
} usb_pd_frame_t;

size_t usb_pd_decode(const uint8_t *cc, uint32_t samples, uint32_t rate,
                     usb_pd_frame_t *frames, size_t capacity);
const char *usb_pd_ordered_set_name(usb_pd_ordered_set_t ordered_set);
const char *usb_pd_status_name(usb_pd_status_t status);
const char *usb_pd_message_name(uint16_t header);

#endif
