#include "uart_decode.h"

#include <math.h>

#define FRAME_BITS 10
#define ESTIMATE_EDGES 160

static unsigned sample(const uint8_t *bits, uint32_t index)
{
    return (bits[index / 8] >> (index % 8)) & 1u;
}

static bool next_frame(const uint8_t *bits, uint32_t samples, double period,
                       uint32_t *cursor, uart_frame_t *frame)
{
    const uint32_t last_center = (uint32_t)(9.5 * period);
    for (uint32_t start = *cursor;
         start < samples && last_center < samples - start; ++start) {
        if (!sample(bits, start - 1) || sample(bits, start) ||
                sample(bits, start + (uint32_t)(0.5 * period))) {
            continue;
        }

        uint8_t value = 0;
        for (unsigned bit = 0; bit < 8; ++bit) {
            value |= sample(bits, start + (uint32_t)((1.5 + bit) * period)) << bit;
        }

        const bool error = !sample(bits, start + last_center);
        *frame = (uart_frame_t){start, value, error};
        /* Search from the stop-bit center so rounding cannot skip the next
           start edge. On a framing error, look for a new falling edge. */
        *cursor = start + (error ? 1 : last_center + 1);
        return true;
    }
    return false;
}

static double score_baud(const uint8_t *bits, uint32_t samples,
                         const uint32_t *edges, size_t edge_count, double period)
{
    unsigned good = 0;
    unsigned errors = 0;
    double alignment = 0;
    const uint32_t last_center = (uint32_t)(9.5 * period);
    uint32_t next_start = 1;
    /* Edges begin with a falling edge and alternate polarity. */
    for (size_t i = 0; i < edge_count; i += 2) {
        const uint32_t start = edges[i];
        if (last_center >= samples - start) {
            break;
        }
        if (start < next_start || sample(bits, start + (uint32_t)(0.5 * period))) {
            continue;
        }
        if (!sample(bits, start + last_center)) {
            ++errors;
            continue;
        }
        ++good;
        next_start = start + last_center + 1;
        for (size_t j = i + 1; j < edge_count && edges[j] < next_start; ++j) {
            const double position = (edges[j] - start) / period;
            const double distance = fabs(position - round(position));
            alignment += distance > 0.25 ? -3 : 1 - distance;
        }
    }
    if (good == 0) {
        return 0;
    }
    return 2.0 * good + alignment - 4.0 * errors;
}

uint32_t uart_estimate_baud(const uint8_t *bits, uint32_t samples, uint32_t rate)
{
    static const uint32_t common[] = {
        300, 600, 1200, 2400, 4800, 9600, 14400, 19200, 28800, 31250,
        38400, 57600, 74880, 115200, 230400, 250000, 460800, 500000,
        921600, 1000000, 1500000, 2000000, 3000000, 4000000,
    };
    if (bits == NULL || samples < FRAME_BITS * 4 || rate < 4) {
        return 0;
    }

    /* Score the first transitions, independently of the number of samples
       between transitions. Ignore the initial low level of an incomplete frame. */
    uint32_t edges[ESTIMATE_EDGES];
    size_t edge_count = 0;
    unsigned previous = sample(bits, 0);
    for (uint32_t i = 1; i < samples; ++i) {
        const unsigned level = sample(bits, i);
        if (level != previous && (edge_count != 0 || level == 0)) {
            edges[edge_count++] = i;
            if (edge_count == ESTIMATE_EDGES) {
                samples = i + 1;
                break;
            }
        }
        previous = level;
    }

    uint32_t best = 0;
    double best_score = 2;
    for (size_t i = 0; i < sizeof(common) / sizeof(*common); ++i) {
        if (common[i] > rate / 4) {
            break;
        }
        const double score = score_baud(bits, samples, edges, edge_count,
                                        (double)rate / common[i]);
        if (score > best_score) {
            best_score = score;
            best = common[i];
        }
    }
    return best;
}

size_t uart_decode(const uint8_t *bits, uint32_t samples, uint32_t rate,
                   uint32_t baud, uart_frame_t *frames, size_t capacity)
{
    if (bits == NULL || frames == NULL || baud == 0 || baud > rate / 4) {
        return 0;
    }

    uint32_t cursor = 1;
    size_t count = 0;
    const double period = (double)rate / baud;
    while (count < capacity && next_frame(bits, samples, period, &cursor, &frames[count])) {
        ++count;
    }
    return count;
}
