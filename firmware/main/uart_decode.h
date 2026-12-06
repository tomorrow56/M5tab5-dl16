#ifndef UART_DECODE_H
#define UART_DECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t start_sample;
    uint8_t value;
    bool framing_error;
} uart_frame_t;

/* Idle-high, LSB-first 8N1, with at least four samples per bit. */
uint32_t uart_estimate_baud(const uint8_t *bits, uint32_t samples, uint32_t rate);
size_t uart_decode(const uint8_t *bits, uint32_t samples, uint32_t rate,
                   uint32_t baud, uart_frame_t *frames, size_t capacity);

#endif
