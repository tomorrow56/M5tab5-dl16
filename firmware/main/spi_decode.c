#include "spi_decode.h"

static unsigned level(const uint8_t *channel, uint32_t index)
{
    return channel == NULL ? 0u :
           ((unsigned)channel[index / 8u] >> (index % 8u)) & 1u;
}

size_t spi_decode(const uint8_t *clock, const uint8_t *mosi,
                  const uint8_t *miso, const uint8_t *cs, uint32_t samples,
                  const spi_config_t *config, spi_frame_t *frames,
                  size_t capacity)
{
    if (clock == NULL || (mosi == NULL && miso == NULL) ||
            config == NULL || frames == NULL || samples < 2u ||
            capacity == 0u || config->mode > 3u ||
            config->word_bits == 0u || config->word_bits > 32u) {
        return 0;
    }

    const unsigned idle = config->mode >> 1u;
    const unsigned sample_level = (config->mode & 1u) != 0u ? idle :
                                  1u - idle;
    bool active = cs == NULL ||
                  level(cs, 0) == (unsigned)config->cs_active_high;
    unsigned previous = level(clock, 0);
    unsigned bits = 0;
    size_t count = 0;
    spi_frame_t frame = {0};
    for (uint32_t i = 1; i < samples && count < capacity; ++i) {
        const unsigned current = level(clock, i);
        const bool selected = cs == NULL ||
                              level(cs, i) == (unsigned)config->cs_active_high;
        if (!selected || !active) {
            bits = 0;
            frame = (spi_frame_t){0};
        } else if (current != previous && current == sample_level) {
            if (bits == 0u) {
                frame.start_sample = i;
            }
            if (config->lsb_first) {
                frame.mosi |= (uint32_t)level(mosi, i) << bits;
                frame.miso |= (uint32_t)level(miso, i) << bits;
            } else {
                frame.mosi = (frame.mosi << 1u) | level(mosi, i);
                frame.miso = (frame.miso << 1u) | level(miso, i);
            }
            ++bits;
            if (bits == config->word_bits) {
                frame.end_sample = i;
                frames[count++] = frame;
                bits = 0;
                frame = (spi_frame_t){0};
            }
        }
        active = selected;
        previous = current;
    }
    return count;
}
