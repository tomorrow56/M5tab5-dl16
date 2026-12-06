#include "i2c_decode.h"

static unsigned level(const uint8_t *channel, uint32_t index)
{
    return (channel[index / 8] >> (index % 8)) & 1u;
}

size_t i2c_trace_decode(const uint8_t *sda, const uint8_t *scl,
                        uint32_t samples, i2c_trace_event_t *events,
                        size_t capacity)
{
    if (sda == NULL || scl == NULL || events == NULL || samples < 2 || capacity == 0) {
        return 0;
    }

    unsigned old_sda = level(sda, 0);
    unsigned old_scl = level(scl, 0);
    size_t count = 0;
    bool active = false;
    bool address = false;
    unsigned bits = 0;
    uint32_t byte_start = 0;
    uint8_t value = 0;

    for (uint32_t i = 1; i < samples && count < capacity; ++i) {
        unsigned new_sda = level(sda, i);
        unsigned new_scl = level(scl, i);

        /* Require SCL to be high on both samples. A transition captured in
           the same sample as an SCL edge cannot establish START/STOP order. */
        if (old_scl && new_scl && new_sda != old_sda) {
            if (!new_sda) {
                events[count++] = (i2c_trace_event_t){
                    .sample = i,
                    .kind = active ? I2C_TRACE_RESTART : I2C_TRACE_START,
                };
                active = true;
                address = true;
            } else if (active) {
                events[count++] = (i2c_trace_event_t){.sample = i, .kind = I2C_TRACE_STOP};
                active = false;
            }
            bits = 0;
            value = 0;
        } else if (active && !old_scl && new_scl) {
            if (bits == 0) {
                byte_start = i;
            }
            if (bits < 8) {
                value = (uint8_t)((value << 1) | new_sda);
                ++bits;
            } else {
                events[count++] = (i2c_trace_event_t){
                    .sample = byte_start,
                    .kind = address ? I2C_TRACE_ADDRESS : I2C_TRACE_DATA,
                    .value = value,
                    .ack = new_sda == 0,
                };
                address = false;
                bits = 0;
                value = 0;
            }
        }
        old_sda = new_sda;
        old_scl = new_scl;
    }
    return count;
}
