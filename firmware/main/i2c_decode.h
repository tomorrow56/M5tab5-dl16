#ifndef I2C_DECODE_H
#define I2C_DECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    I2C_TRACE_START,
    I2C_TRACE_RESTART,
    I2C_TRACE_STOP,
    I2C_TRACE_ADDRESS,
    I2C_TRACE_DATA,
} i2c_trace_kind_t;

typedef struct {
    uint32_t sample;
    i2c_trace_kind_t kind;
    uint8_t value;  /* Address byte includes the R/W bit. */
    bool ack;
} i2c_trace_event_t;

/* Decode LSB-packed channel samples. Bytes are transmitted MSB first. */
size_t i2c_trace_decode(const uint8_t *sda, const uint8_t *scl,
                        uint32_t samples, i2c_trace_event_t *events,
                        size_t capacity);

#endif
