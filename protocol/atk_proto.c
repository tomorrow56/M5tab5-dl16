/*
 * atk_proto.c - command builders, interleave, RLE expansion.
 * Clean-room implementation from the documented wire formats in
 * atk-logic/PROTOCOL-NOTES.md. See atk_proto.h for the format summary.
 */
#include "atk_proto.h"

#include <math.h>
#include <string.h>

#include "atk_crc.h"

const uint32_t atk_rates_mhz[11] = {1, 2, 4, 5, 10, 20, 25, 40, 50, 100, 200};

/*
 * Round to nearest integer, ties to even. This matches the rounding
 * used by the reference implementation (Python round()) for the
 * threshold byte and the PWM divider values, keeping generated
 * payloads byte-identical for half-way inputs.
 */
static uint32_t atk_round_u32(double x)
{
    double fl = floor(x);
    double frac = x - fl;
    uint32_t i = (uint32_t)fl;

    if (frac > 0.5) {
        return i + 1;
    }
    if (frac < 0.5) {
        return i;
    }
    return (i & 1u) ? i + 1 : i; /* exactly .5: round to even */
}

static void atk_put_le40(uint8_t *dst, uint64_t v)
{
    int i;
    for (i = 0; i < 5; i++) {
        dst[i] = (uint8_t)(v & 0xFFu);
        v >>= 8;
    }
}

static void atk_put_le32(uint8_t *dst, uint32_t v)
{
    int i;
    for (i = 0; i < 4; i++) {
        dst[i] = (uint8_t)(v & 0xFFu);
        v >>= 8;
    }
}

/* ---------------- Raw commands ---------------- */

size_t atk_build_raw(uint8_t out[ATK_RAW_CMD_SIZE], uint8_t code,
                     const uint8_t *data, size_t data_len)
{
    if (data_len > ATK_RAW_CMD_SIZE - 2) {
        return 0;
    }
    memset(out, 0, ATK_RAW_CMD_SIZE);
    out[0] = 0x0A;
    out[1] = code;
    if (data_len > 0) {
        memcpy(out + 2, data, data_len);
    }
    return ATK_RAW_CMD_SIZE;
}

size_t atk_build_wake(uint8_t out[ATK_RAW_CMD_SIZE])
{
    const uint8_t state = 0x01; /* 1 = wake FPGA */
    return atk_build_raw(out, ATK_RAW_SET_RESET_STATE, &state, 1);
}

/* ---------------- Interleave / deinterleave ---------------- */

int atk_interleave(const uint8_t *src, uint8_t *dst, size_t len)
{
    size_t base, j;
    int lane, k;

    if (src == NULL || dst == NULL || len == 0 || (len % ATK_BLOCK_SIZE) != 0) {
        return -1;
    }
    for (base = 0; base < len; base += ATK_BLOCK_SIZE) {
        for (j = 0; j < 256; j++) {
            for (lane = 0; lane < 4; lane++) {
                for (k = 0; k < 2; k++) {
                    dst[base + (size_t)lane * 512 + 2 * j + (size_t)k] =
                        src[base + (4 * j + (size_t)lane) * 2 + (size_t)k];
                }
            }
        }
    }
    return 0;
}

int atk_deinterleave(const uint8_t *src, uint8_t *dst, size_t len)
{
    size_t base, j;
    int lane, k;

    if (src == NULL || dst == NULL || len == 0 || (len % ATK_BLOCK_SIZE) != 0) {
        return -1;
    }
    for (base = 0; base < len; base += ATK_BLOCK_SIZE) {
        for (j = 0; j < 256; j++) {
            for (lane = 0; lane < 4; lane++) {
                for (k = 0; k < 2; k++) {
                    dst[base + (4 * j + (size_t)lane) * 2 + (size_t)k] =
                        src[base + (size_t)lane * 512 + 2 * j + (size_t)k];
                }
            }
        }
    }
    return 0;
}

/* ---------------- Framed commands ---------------- */

size_t atk_build_framed(uint8_t *out, size_t out_cap, uint8_t code,
                        const uint8_t *data, size_t data_len)
{
    /* frame = [8 x 0x00][0x0A][code][len+1][data][0x0B][CRC32-LE] */
    const size_t payload_len = data_len + 2;
    const size_t frame_len = 8 + 1 + payload_len + 1 + 4;
    const size_t total = (frame_len + ATK_BLOCK_SIZE - 1) /
                         ATK_BLOCK_SIZE * ATK_BLOCK_SIZE;
    uint32_t crc;
    size_t base;
    uint8_t block[ATK_BLOCK_SIZE];

    if (data_len > 254 || out == NULL || out_cap < total) {
        return 0;
    }
    memset(out, 0, total);
    out[8] = 0x0A;
    out[9] = code;
    out[10] = (uint8_t)(data_len + 1);
    if (data_len > 0) {
        memcpy(out + 11, data, data_len);
    }
    out[11 + data_len] = 0x0B;
    crc = atk_crc32(out + 9, payload_len);
    atk_put_le32(out + 12 + data_len, crc);

    /* Interleave each 2048-byte block in place via a scratch copy. */
    for (base = 0; base < total; base += ATK_BLOCK_SIZE) {
        memcpy(block, out + base, ATK_BLOCK_SIZE);
        if (atk_interleave(block, out + base, ATK_BLOCK_SIZE) != 0) {
            return 0;
        }
    }
    return total;
}

size_t atk_build_get_device_data(uint8_t *out, size_t out_cap)
{
    return atk_build_framed(out, out_cap, ATK_CMD_GET_DEVICE_DATA, NULL, 0);
}

size_t atk_build_stop(uint8_t *out, size_t out_cap)
{
    return atk_build_framed(out, out_cap, ATK_CMD_STOP, NULL, 0);
}

size_t atk_build_exit(uint8_t *out, size_t out_cap)
{
    return atk_build_framed(out, out_cap, ATK_CMD_EXIT, NULL, 0);
}

/* ---------------- 0x11 capture configuration ---------------- */

int atk_rate_index(uint32_t rate_mhz)
{
    int i;
    for (i = 0; i < ATK_RATE_COUNT; i++) {
        if (atk_rates_mhz[i] == rate_mhz) {
            return i;
        }
    }
    return -1;
}

size_t atk_build_param_setting(uint8_t out[ATK_PARAM_SETTING_LEN],
                               const atk_config_t *cfg)
{
    int idx = atk_rate_index(cfg->rate_mhz);
    uint8_t flags = 0;
    uint8_t thr;
    uint32_t trig_depth;

    if (idx < 0) {
        return 0;
    }
    if (cfg->buffer_mode) {
        flags |= ATK_FLAG_BUFFER;
    }
    if (cfg->rle) {
        flags |= ATK_FLAG_RLE;
    }
    thr = (uint8_t)(atk_round_u32(fabs(cfg->threshold_v) * 10.0) & 0x7Fu);
    if (cfg->threshold_v < 0) {
        thr |= 0x80u;
    }
    trig_depth = cfg->trigger_depth ? cfg->trigger_depth : cfg->depth / 2;

    out[0] = flags;
    out[1] = thr;
    out[2] = (uint8_t)(idx + 1);
    atk_put_le40(out + 3, cfg->depth);
    atk_put_le40(out + 8, trig_depth);
    return ATK_PARAM_SETTING_LEN;
}

/* ---------------- 0x12 trigger payload ---------------- */

size_t atk_build_trigger(uint8_t out[ATK_TRIGGER_PAYLOAD_LEN],
                         const atk_trig_type_t types[ATK_CHANNELS],
                         bool immediate)
{
    int pair;

    for (pair = 0; pair < ATK_CHANNELS / 2; pair++) {
        uint8_t b = 0;
        atk_trig_type_t t = types[2 * pair]; /* even channel: high nibble */
        if (t != ATK_TRIG_NONE) {
            b |= 0x80u;
            if (t == ATK_TRIG_RISING || t == ATK_TRIG_ANY ||
                t == ATK_TRIG_BOTH_EDGES) {
                b |= 0x10u;
            }
            if (t == ATK_TRIG_FALLING || t == ATK_TRIG_ANY ||
                t == ATK_TRIG_BOTH_EDGES) {
                b |= 0x20u;
            }
            if (t == ATK_TRIG_HIGH || t == ATK_TRIG_ANY) {
                b |= 0x40u;
            }
        }
        t = types[2 * pair + 1]; /* odd channel: low nibble */
        if (t != ATK_TRIG_NONE) {
            b |= 0x08u;
            if (t == ATK_TRIG_RISING || t == ATK_TRIG_ANY ||
                t == ATK_TRIG_BOTH_EDGES) {
                b |= 0x01u;
            }
            if (t == ATK_TRIG_FALLING || t == ATK_TRIG_ANY ||
                t == ATK_TRIG_BOTH_EDGES) {
                b |= 0x02u;
            }
            if (t == ATK_TRIG_HIGH || t == ATK_TRIG_ANY) {
                b |= 0x04u;
            }
        }
        out[pair] = b;
    }
    out[ATK_TRIGGER_PAYLOAD_LEN - 1] = immediate ? 0x01 : 0x00;
    return ATK_TRIGGER_PAYLOAD_LEN;
}

/* ---------------- 0x17 PWM control ---------------- */

size_t atk_build_pwm_start(uint8_t out[ATK_PWM_START_LEN], int index,
                           uint32_t hz, double duty_pct)
{
    uint32_t maxhz, cnt;
    double duty = duty_pct;

    if ((index != 0 && index != 1) || hz == 0 || hz > 200000000u) {
        return 0;
    }
    if (duty < 0) {
        duty = 0;
    }
    if (duty > 100) {
        duty = 100;
    }
    maxhz = atk_round_u32(200000000.0 / (double)hz);
    cnt = atk_round_u32((double)maxhz * duty / 100.0);
    out[0] = (index == 0) ? 0x11 : 0x21;
    atk_put_le32(out + 1, maxhz);
    atk_put_le32(out + 5, cnt);
    return ATK_PWM_START_LEN;
}

size_t atk_build_pwm_stop(uint8_t out[ATK_PWM_STOP_LEN], int index)
{
    if (index != 0 && index != 1) {
        return 0;
    }
    out[0] = (index == 0) ? 0x10 : 0x20;
    return ATK_PWM_STOP_LEN;
}

/* ---------------- RLE ---------------- */

size_t atk_rle_expanded_size(const uint8_t *payload, size_t len)
{
    size_t total = 0;
    size_t i;

    if (payload == NULL || len < 2) {
        return 0;
    }
    for (i = 2; i + 1 < len; i += 2) {
        total += payload[i]; /* count byte; 0 contributes nothing */
    }
    return total;
}

size_t atk_rle_expand(const uint8_t *payload, size_t len,
                      uint8_t *out, size_t out_cap)
{
    size_t need = atk_rle_expanded_size(payload, len);
    size_t i, pos = 0;

    if (need > out_cap) {
        return (size_t)-1;
    }
    if (need > 0 && out == NULL) {
        return (size_t)-1;
    }
    for (i = 2; i + 1 < len; i += 2) {
        uint8_t count = payload[i];
        if (count) {
            memset(out + pos, payload[i + 1], count);
            pos += count;
        }
    }
    return pos;
}
