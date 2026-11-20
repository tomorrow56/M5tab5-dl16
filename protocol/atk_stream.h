/*
 * atk_stream.h - incremental parser for the DL16 response stream,
 * a per-channel capture accumulator, and a USB-record layer that
 * applies the deinterleave rules.
 *
 * Response frame format: [0x0A][order][len 2B LE][data][0x00][0x0B]
 *   order 1: sample data, data = [channel][reserved][sample bytes...]
 *            (each byte = 8 samples, LSB first); in RLE mode the bytes
 *            after the 2-byte header are (count, value) pairs.
 *   order 3: capture info: [0xFF][0x00][trigger/record position 5B LE]
 *            [per-channel amount 5B LE x 16][tail]. The first field is
 *            NOT an absolute trigger time (notes section 4.1).
 *   order 4: command acknowledgement ([0xFF][0x00][cmd][0x03]).
 *   order 5: capture progress (Buffer mode only).
 *   order 6: transfer complete.
 *
 * Deinterleave rules (notes section 4): response data arrives in USB
 * read records; a record of >= 2048 bytes consists of 2048-aligned
 * interleaved blocks, while a short record (< 2048 bytes) is a raw,
 * non-interleaved short response and must be parsed as-is.
 *
 * Clean-room implementation from the documented formats; no ESP-IDF
 * dependencies (allocation goes through a replaceable allocator so
 * the ESP-IDF port can route it to PSRAM).
 */
#ifndef ATK_STREAM_H
#define ATK_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "atk_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- Allocator ---------------- */
typedef struct {
    void *(*alloc)(void *user, size_t size);
    void *(*realloc)(void *user, void *ptr, size_t size);
    void (*free)(void *user, void *ptr);
    void *user;
} atk_allocator_t;

/* ---------------- Frame parser ---------------- */
typedef struct {
    uint8_t order;
    const uint8_t *payload; /* valid only during the callback */
    uint16_t len;
} atk_frame_t;

typedef void (*atk_frame_cb)(void *user, const atk_frame_t *frame);

/*
 * Incremental, resynchronising frame parser over caller-provided
 * storage. Bytes that do not start a valid frame are skipped one at
 * a time (mirroring the reference parser); an incomplete trailing
 * frame is retained until more data is fed. The callback must copy
 * anything it wants to keep: the payload pointer is invalidated by
 * the next feed.
 */
typedef struct {
    uint8_t *buf;
    size_t cap;
    size_t len;  /* valid bytes in buf */
    size_t scan; /* parse cursor: bytes before it are consumed */
    atk_frame_cb cb;
    void *user;
    bool overflow; /* a frame (plus backlog) exceeded the storage */
} atk_parser_t;

void atk_parser_init(atk_parser_t *p, uint8_t *storage, size_t cap,
                     atk_frame_cb cb, void *user);
void atk_parser_feed(atk_parser_t *p, const uint8_t *data, size_t len);

/* ---------------- Capture accumulator ---------------- */
/* Default parser storage: the largest frame is 4 + 65535 + 2 bytes,
 * so 128 KiB leaves room for a full frame plus backlog. */
#define ATK_PARSER_STORAGE_SIZE (128u * 1024u)

typedef struct {
    atk_parser_t parser;
    uint8_t *parser_storage; /* owned, allocated via alloc */
    atk_allocator_t alloc;
    bool rle;

    /* Per-channel sample bytes (bit-packed, LSB first). Owned. */
    uint8_t *chan[ATK_CHANNELS];
    size_t chan_len[ATK_CHANNELS];
    size_t chan_cap[ATK_CHANNELS];

    /* Frame statistics. */
    uint32_t frames_total;
    uint32_t data_frames;     /* order 1 */
    uint32_t info_frames;     /* order 3 */
    uint32_t ack_frames;      /* order 4 */
    uint32_t progress_frames; /* order 5 */
    uint32_t complete_frames; /* order 6 */
    uint32_t other_frames;

    /* order 1 diagnostics. */
    uint32_t rle_pairs;  /* (count, value) pairs seen (RLE mode) */
    uint64_t wire_bytes; /* order-1 payload bytes after the 2 B header */

    /* order 3 results. */
    bool has_trig_offset;
    uint64_t trig_offset; /* device-reported record/trigger position */
    bool has_info_amounts;
    uint64_t info_amount[ATK_CHANNELS]; /* unit unresolved (~500 B/unit) */

    /* order 4: last acknowledgement payload (up to 4 bytes kept). */
    uint8_t ack[4];
    size_t ack_len;

    bool complete; /* order 6 seen */
    bool error;    /* sticky: allocation failure or parser overflow */
} atk_capture_t;

/*
 * Initialise a capture accumulator. alloc may be NULL to use the C
 * standard library allocator. Returns false on allocation failure.
 */
bool atk_capture_init(atk_capture_t *c, bool rle, const atk_allocator_t *alloc);
void atk_capture_destroy(atk_capture_t *c);

/* Feed plain (already deinterleaved) response bytes. */
void atk_capture_feed(atk_capture_t *c, const uint8_t *data, size_t len);

/* Sample bytes stored for a channel (bit-packed; samples = len * 8). */
size_t atk_capture_channel_bytes(const atk_capture_t *c, int ch);

/* ---------------- USB record layer ---------------- */
/*
 * Wraps a capture accumulator with the record-oriented deinterleave
 * rules: feed one USB bulk-IN read at a time.
 *   - record < 2048 B: short response, parsed raw (never deinterleaved);
 *   - record >= 2048 B: complete 2048 blocks are deinterleaved and
 *     parsed; a trailing partial block (< 2048 B) is held and
 *     prepended to the next record (the reference host code drops
 *     such tails; holding them is a deliberate, safer divergence -
 *     on the real device, stream records are 2048-aligned anyway).
 */
typedef struct {
    atk_capture_t cap;
    uint8_t pending[ATK_BLOCK_SIZE];
    size_t pending_len;
    uint8_t block[ATK_BLOCK_SIZE]; /* deinterleave scratch */
} atk_rx_t;

bool atk_rx_init(atk_rx_t *rx, bool rle, const atk_allocator_t *alloc);
void atk_rx_destroy(atk_rx_t *rx);
void atk_rx_feed_record(atk_rx_t *rx, const uint8_t *record, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* ATK_STREAM_H */
