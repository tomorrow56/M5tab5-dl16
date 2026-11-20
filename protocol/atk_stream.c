/*
 * atk_stream.c - incremental frame parser, capture accumulator and
 * USB record layer. Behaviour mirrors the reference implementation
 * (atk-logic/atkproto.py FrameStream) where the notes document it:
 * resync by single-byte steps on a bad terminator, wait for more
 * data on an incomplete frame, order-3 trigger offset taken from
 * payload bytes [2..7), RLE expansion of order-1 payloads.
 */
#include "atk_stream.h"

#include <stdlib.h>
#include <string.h>

/* ---------------- Allocator defaults ---------------- */

static void *atk_std_alloc(void *user, size_t size)
{
    (void)user;
    return malloc(size);
}

static void *atk_std_realloc(void *user, void *ptr, size_t size)
{
    (void)user;
    return realloc(ptr, size);
}

static void atk_std_free(void *user, void *ptr)
{
    (void)user;
    free(ptr);
}

static atk_allocator_t atk_default_allocator(void)
{
    atk_allocator_t a;
    a.alloc = atk_std_alloc;
    a.realloc = atk_std_realloc;
    a.free = atk_std_free;
    a.user = NULL;
    return a;
}

/* ---------------- Frame parser ---------------- */

void atk_parser_init(atk_parser_t *p, uint8_t *storage, size_t cap,
                     atk_frame_cb cb, void *user)
{
    p->buf = storage;
    p->cap = cap;
    p->len = 0;
    p->scan = 0;
    p->cb = cb;
    p->user = user;
    p->overflow = false;
}

static void atk_parser_compact(atk_parser_t *p)
{
    if (p->scan > 0) {
        memmove(p->buf, p->buf + p->scan, p->len - p->scan);
        p->len -= p->scan;
        p->scan = 0;
    }
}

static void atk_parser_process(atk_parser_t *p)
{
    size_t i = p->scan;
    const size_t n = p->len;

    while (i < n) {
        uint16_t flen;
        size_t end;
        atk_frame_t frame;

        if (p->buf[i] != 0x0A) {
            i++;
            continue;
        }
        if (i + 4 >= n) {
            break; /* header not fully received yet */
        }
        flen = (uint16_t)(p->buf[i + 2] | ((uint16_t)p->buf[i + 3] << 8));
        end = i + 4 + flen;
        if (end + 1 >= n) {
            break; /* frame not fully received yet */
        }
        if (p->buf[end] != 0x00 || p->buf[end + 1] != 0x0B) {
            i++; /* false start byte: resync by one byte */
            continue;
        }
        frame.order = p->buf[i + 1];
        frame.payload = p->buf + i + 4;
        frame.len = flen;
        if (p->cb) {
            p->cb(p->user, &frame);
        }
        i = end + 2;
    }
    p->scan = i;
}

void atk_parser_feed(atk_parser_t *p, const uint8_t *data, size_t len)
{
    while (len > 0) {
        size_t space, take;

        atk_parser_process(p);
        atk_parser_compact(p);
        space = p->cap - p->len;
        if (space == 0) {
            p->overflow = true; /* single frame exceeds storage */
            return;
        }
        take = (len < space) ? len : space;
        memcpy(p->buf + p->len, data, take);
        p->len += take;
        data += take;
        len -= take;
    }
    atk_parser_process(p);
    atk_parser_compact(p);
}

/* ---------------- Capture accumulator ---------------- */

static uint64_t atk_get_le40(const uint8_t *src)
{
    uint64_t v = 0;
    int i;
    for (i = 4; i >= 0; i--) {
        v = (v << 8) | src[i];
    }
    return v;
}

static bool atk_chan_reserve(atk_capture_t *c, int ch, size_t extra)
{
    size_t need = c->chan_len[ch] + extra;
    size_t ncap;
    uint8_t *nb;

    if (need <= c->chan_cap[ch]) {
        return true;
    }
    ncap = c->chan_cap[ch] ? c->chan_cap[ch] : 4096;
    while (ncap < need) {
        ncap *= 2;
    }
    nb = (uint8_t *)c->alloc.realloc(c->alloc.user, c->chan[ch], ncap);
    if (nb == NULL) {
        return false;
    }
    c->chan[ch] = nb;
    c->chan_cap[ch] = ncap;
    return true;
}

static void atk_capture_on_frame(void *user, const atk_frame_t *frame)
{
    atk_capture_t *c = (atk_capture_t *)user;
    const uint8_t *pl = frame->payload;
    const size_t len = frame->len;

    c->frames_total++;
    switch (frame->order) {
    case 1: { /* sample data */
        uint8_t ch;
        c->data_frames++;
        if (len < 2) {
            break;
        }
        c->wire_bytes += (uint64_t)(len - 2);
        if (c->rle) {
            c->rle_pairs += (uint32_t)((len - 2) / 2);
        }
        ch = pl[0];
        if (ch >= ATK_CHANNELS) {
            break; /* device sends 0..15; ignore anything else */
        }
        if (c->rle) {
            size_t need = atk_rle_expanded_size(pl, len);
            if (need > 0) {
                if (!atk_chan_reserve(c, ch, need)) {
                    c->error = true;
                    break;
                }
                if (atk_rle_expand(pl, len, c->chan[ch] + c->chan_len[ch],
                                   need) == (size_t)-1) {
                    c->error = true;
                    break;
                }
                c->chan_len[ch] += need;
            }
        } else if (len > 2) {
            if (!atk_chan_reserve(c, ch, len - 2)) {
                c->error = true;
                break;
            }
            memcpy(c->chan[ch] + c->chan_len[ch], pl + 2, len - 2);
            c->chan_len[ch] += len - 2;
        }
        break;
    }
    case 3: /* capture info */
        c->info_frames++;
        if (len >= 7) {
            c->has_trig_offset = true;
            c->trig_offset = atk_get_le40(pl + 2);
        }
        if (len >= 87) { /* 2 hdr + 5 first + 16 x 5 channel fields */
            int k;
            c->has_info_amounts = true;
            for (k = 0; k < ATK_CHANNELS; k++) {
                c->info_amount[k] = atk_get_le40(pl + 7 + 5 * k);
            }
        }
        break;
    case 4: /* command acknowledgement */
        c->ack_frames++;
        c->ack_len = (len < sizeof(c->ack)) ? len : sizeof(c->ack);
        if (c->ack_len > 0) {
            memcpy(c->ack, pl, c->ack_len);
        }
        break;
    case 5: /* progress (Buffer mode only) */
        c->progress_frames++;
        break;
    case 6: /* transfer complete */
        c->complete_frames++;
        c->complete = true;
        break;
    default:
        c->other_frames++;
        break;
    }
}

bool atk_capture_init(atk_capture_t *c, bool rle, const atk_allocator_t *alloc)
{
    memset(c, 0, sizeof(*c));
    c->alloc = alloc ? *alloc : atk_default_allocator();
    c->rle = rle;
    c->parser_storage =
        (uint8_t *)c->alloc.alloc(c->alloc.user, ATK_PARSER_STORAGE_SIZE);
    if (c->parser_storage == NULL) {
        return false;
    }
    atk_parser_init(&c->parser, c->parser_storage, ATK_PARSER_STORAGE_SIZE,
                    atk_capture_on_frame, c);
    return true;
}

void atk_capture_destroy(atk_capture_t *c)
{
    int i;
    if (c == NULL) {
        return;
    }
    for (i = 0; i < ATK_CHANNELS; i++) {
        c->alloc.free(c->alloc.user, c->chan[i]);
        c->chan[i] = NULL;
    }
    c->alloc.free(c->alloc.user, c->parser_storage);
    c->parser_storage = NULL;
}

void atk_capture_feed(atk_capture_t *c, const uint8_t *data, size_t len)
{
    atk_parser_feed(&c->parser, data, len);
    if (c->parser.overflow) {
        c->error = true;
    }
}

size_t atk_capture_channel_bytes(const atk_capture_t *c, int ch)
{
    if (ch < 0 || ch >= ATK_CHANNELS) {
        return 0;
    }
    return c->chan_len[ch];
}

/* ---------------- USB record layer ---------------- */

bool atk_rx_init(atk_rx_t *rx, bool rle, const atk_allocator_t *alloc)
{
    memset(rx, 0, sizeof(*rx));
    return atk_capture_init(&rx->cap, rle, alloc);
}

void atk_rx_destroy(atk_rx_t *rx)
{
    if (rx != NULL) {
        atk_capture_destroy(&rx->cap);
    }
}

void atk_rx_feed_record(atk_rx_t *rx, const uint8_t *record, size_t len)
{
    size_t off = 0;

    if (len < ATK_BLOCK_SIZE && rx->pending_len == 0) {
        /* Short response: raw, never deinterleaved. */
        atk_capture_feed(&rx->cap, record, len);
        return;
    }
    if (rx->pending_len > 0) {
        size_t take = ATK_BLOCK_SIZE - rx->pending_len;
        if (take > len) {
            take = len;
        }
        memcpy(rx->pending + rx->pending_len, record, take);
        rx->pending_len += take;
        off += take;
        if (rx->pending_len == ATK_BLOCK_SIZE) {
            if (atk_deinterleave(rx->pending, rx->block, ATK_BLOCK_SIZE) == 0) {
                atk_capture_feed(&rx->cap, rx->block, ATK_BLOCK_SIZE);
            }
            rx->pending_len = 0;
        }
    }
    while (len - off >= ATK_BLOCK_SIZE) {
        if (atk_deinterleave(record + off, rx->block, ATK_BLOCK_SIZE) == 0) {
            atk_capture_feed(&rx->cap, rx->block, ATK_BLOCK_SIZE);
        }
        off += ATK_BLOCK_SIZE;
    }
    if (off < len) {
        /* Hold the partial block for the next record. */
        memcpy(rx->pending, record + off, len - off);
        rx->pending_len = len - off;
    }
}
