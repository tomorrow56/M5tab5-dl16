#include "spi_decode.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t trace[4][1024];
static uint32_t samples;

static void hold(unsigned clock, unsigned mosi, unsigned miso, unsigned cs)
{
    const unsigned values[] = {clock, mosi, miso, cs};
    for (unsigned tick = 0; tick < 3u; ++tick) {
        assert(samples < sizeof(trace[0]) * 8u);
        for (unsigned ch = 0; ch < 4u; ++ch) {
            trace[ch][samples / 8u] |=
                (uint8_t)(values[ch] << (samples % 8u));
        }
        ++samples;
    }
}

static void word(const spi_config_t *config, uint32_t tx, uint32_t rx,
                 unsigned width)
{
    const unsigned idle = config->mode >> 1u;
    for (unsigned i = 0; i < width; ++i) {
        const unsigned shift = config->lsb_first ? i :
                               config->word_bits - 1u - i;
        const unsigned mosi = (tx >> shift) & 1u;
        const unsigned miso = (rx >> shift) & 1u;
        if ((config->mode & 1u) == 0u) {
            hold(idle, mosi, miso, config->cs_active_high);
            hold(1u - idle, mosi, miso, config->cs_active_high);
            hold(idle, mosi, miso, config->cs_active_high);
        } else {
            hold(1u - idle, mosi, miso, config->cs_active_high);
            hold(idle, mosi, miso, config->cs_active_high);
        }
    }
}

static void check(spi_config_t config)
{
    memset(trace, 0, sizeof(trace));
    samples = 0;
    const unsigned idle = config.mode >> 1u;
    const uint32_t mask = UINT32_MAX >> (32u - config.word_bits);
    const uint32_t tx = UINT32_C(0xa53697e1) & mask;
    const uint32_t rx = UINT32_C(0x59c2683e) & mask;
    spi_frame_t frames[8];
    hold(idle, 0, 0, !config.cs_active_high);
    hold(idle, 0, 0, config.cs_active_high);
    const uint32_t first = samples;
    word(&config, tx, rx, config.word_bits);
    word(&config, rx, tx, config.word_bits);
    const uint32_t complete = samples;
    hold(idle, 0, 0, !config.cs_active_high);
    hold(idle, 0, 0, config.cs_active_high);
    word(&config, tx, rx, config.word_bits - 1u);
    hold(idle, 0, 0, !config.cs_active_high);
    hold(idle, 0, 0, config.cs_active_high);
    word(&config, tx, rx, config.word_bits);
    hold(idle, 0, 0, !config.cs_active_high);
    assert(spi_decode(trace[0], trace[1], trace[2], trace[3], samples,
                      &config, frames, 8) == 3);
    assert(frames[0].mosi == tx && frames[0].miso == rx);
    assert(frames[1].mosi == rx && frames[1].miso == tx);
    assert(frames[2].mosi == tx && frames[2].miso == rx);
    assert(frames[0].start_sample == first + 3u);
    assert(frames[0].end_sample > frames[0].start_sample ||
           config.word_bits == 1u);
    assert(spi_decode(trace[0], trace[1], NULL, trace[3], samples,
                      &config, frames, 1) == 1);
    assert(frames[0].mosi == tx && frames[0].miso == 0);
    assert(spi_decode(trace[0], NULL, trace[2], trace[3], samples,
                      &config, frames, 1) == 1);
    assert(frames[0].mosi == 0 && frames[0].miso == rx);
    assert(spi_decode(trace[0], trace[1], trace[2], NULL, complete,
                      &config, frames, 8) == 2);
    assert(frames[1].mosi == rx && frames[1].miso == tx);
    assert(spi_decode(trace[0], trace[1], trace[2], trace[3],
                      first + 3u, &config, frames, 8) == 0);
    assert(spi_decode(trace[0], trace[1], trace[2], trace[3], samples,
                      &config, frames, 0) == 0);
    assert(spi_decode(NULL, trace[1], trace[2], trace[3], samples,
                      &config, frames, 8) == 0);
    assert(spi_decode(trace[0], NULL, NULL, trace[3], samples,
                      &config, frames, 8) == 0);
    assert(spi_decode(trace[0], trace[1], trace[2], trace[3], samples,
                      NULL, frames, 8) == 0);
    assert(spi_decode(trace[0], trace[1], trace[2], trace[3], samples,
                      &config, NULL, 8) == 0);
    config.mode = 4;
    assert(spi_decode(trace[0], trace[1], trace[2], trace[3], samples,
                      &config, frames, 8) == 0);
    config.mode = 0;
    config.word_bits = 33;
    assert(spi_decode(trace[0], trace[1], trace[2], trace[3], samples,
                      &config, frames, 8) == 0);
    config.word_bits = 0;
    assert(spi_decode(trace[0], trace[1], trace[2], trace[3], samples,
                      &config, frames, 8) == 0);
}

static void check_boundaries(void)
{
    const uint8_t clock[] = {0xa8};
    const uint8_t data[] = {0xff};
    const uint8_t cs[] = {0xc7};
    const spi_config_t config = {0, 1, false, false};
    spi_frame_t frames[4];
    assert(spi_decode(clock, data, NULL, cs, 8, &config, frames, 4) == 1);
    assert(frames[0].start_sample == 5 && frames[0].end_sample == 5);
    assert(spi_decode(clock, data, NULL, cs, 5, &config, frames, 4) == 0);
    assert(spi_decode(clock, data, NULL, cs, 1, &config, frames, 4) == 0);
    assert(spi_decode(clock, data, NULL, cs, 0, &config, frames, 4) == 0);
    assert(spi_decode(clock, data, NULL, NULL, 8, &config, frames, 4) == 3);
}

int main(void)
{
    check_boundaries();
    for (uint8_t mode = 0; mode < 4; ++mode) {
        for (uint8_t width = 1; width <= 32; ++width) {
            for (unsigned flags = 0; flags < 4; ++flags) {
                check((spi_config_t){mode, width,
                      (flags & 1u) != 0u, (flags & 2u) != 0u});
            }
        }
    }
    puts("SPI: 512 mode/width/order/polarity combinations passed");
    return 0;
}
