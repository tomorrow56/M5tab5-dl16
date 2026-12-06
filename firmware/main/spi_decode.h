#ifndef SPI_DECODE_H
#define SPI_DECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t mode;
    uint8_t word_bits;
    bool lsb_first;
    bool cs_active_high;
} spi_config_t;

typedef struct {
    uint32_t start_sample;
    uint32_t end_sample;
    uint32_t mosi;
    uint32_t miso;
} spi_frame_t;

size_t spi_decode(const uint8_t *clock, const uint8_t *mosi,
                  const uint8_t *miso, const uint8_t *cs, uint32_t samples,
                  const spi_config_t *config, spi_frame_t *frames,
                  size_t capacity);

#endif
