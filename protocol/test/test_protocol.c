/*
 * test_protocol.c - host-side tests for the ATK protocol layer.
 *
 * Golden vectors in vectors/ (plus vectors.h) are produced by
 * gen_vectors.py from the reference Python implementation
 * (atk-logic/atkproto.py). Every comparison here is byte-for-byte
 * against that reference. Run via run_tests.sh from this directory.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "atk_crc.h"
#include "atk_proto.h"
#include "atk_stream.h"
#include "vectors.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(const char *name, int ok)
{
    if (ok) {
        g_pass++;
        printf("  ok   %s\n", name);
    } else {
        g_fail++;
        printf("  FAIL %s\n", name);
    }
}

static void check_bytes(const char *name, const uint8_t *got, size_t got_len,
                        const uint8_t *want, size_t want_len)
{
    int ok = (got_len == want_len) &&
             (want_len == 0 || memcmp(got, want, want_len) == 0);
    if (!ok) {
        size_t i, n = got_len < want_len ? got_len : want_len;
        printf("       len got=%zu want=%zu\n", got_len, want_len);
        for (i = 0; i < n; i++) {
            if (got[i] != want[i]) {
                printf("       first mismatch at %zu: got 0x%02X want 0x%02X\n",
                       i, got[i], want[i]);
                break;
            }
        }
    }
    check(name, ok);
}

static uint8_t *load(const char *name, size_t *out_len)
{
    char path[256];
    FILE *f;
    long size;
    uint8_t *buf;

    snprintf(path, sizeof(path), "vectors/%s", name);
    f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "cannot open %s\n", path);
        exit(2);
    }
    fseek(f, 0, SEEK_END);
    size = ftell(f);
    fseek(f, 0, SEEK_SET);
    buf = (uint8_t *)malloc(size > 0 ? (size_t)size : 1);
    if (size > 0 && fread(buf, 1, (size_t)size, f) != (size_t)size) {
        fprintf(stderr, "cannot read %s\n", path);
        exit(2);
    }
    fclose(f);
    *out_len = (size_t)size;
    return buf;
}

/* ---------------- CRC ---------------- */
static void test_crc(void)
{
    size_t n1, n2, n3;
    uint8_t *d1 = load("crc_in_1.bin", &n1);
    uint8_t *d2 = load("crc_in_2.bin", &n2);
    uint8_t *d3 = load("crc_in_3.bin", &n3);

    printf("[CRC32 vendor variant]\n");
    check("crc of 'ATK-LOGIC-ANALYZER'", atk_crc32(d1, n1) == CRC_EXP_1);
    check("crc of 0..255", atk_crc32(d2, n2) == CRC_EXP_2);
    check("crc of 1024 random bytes", atk_crc32(d3, n3) == CRC_EXP_3);
    check("crc of empty input", atk_crc32(d1, 0) == CRC_EXP_EMPTY);
    free(d1);
    free(d2);
    free(d3);
}

/* ---------------- Command builders ---------------- */
static void test_param_setting(void)
{
    uint8_t out[ATK_PARAM_SETTING_LEN];
    size_t en;
    uint8_t *exp;

    printf("[0x11 parameter setting]\n");
    {
        atk_config_t cfg = {25, 1000000, 0, 1.5, true, false};
        exp = load("cfg_data_1.bin", &en);
        check("cfg1 build ok", atk_build_param_setting(out, &cfg) == en);
        check_bytes("cfg1 data (25MHz/1M/1.5V/buffer)", out, en, exp, en);
        free(exp);
    }
    {
        atk_config_t cfg = {1, 8000, 1234, -2.5, true, true};
        exp = load("cfg_data_2.bin", &en);
        check("cfg2 build ok", atk_build_param_setting(out, &cfg) == en);
        check_bytes("cfg2 data (1MHz/8k/-2.5V/buffer+rle)", out, en, exp, en);
        free(exp);
    }
    {
        atk_config_t cfg = {200, 400000, 0, 3.3, false, false};
        exp = load("cfg_data_3.bin", &en);
        check("cfg3 build ok", atk_build_param_setting(out, &cfg) == en);
        check_bytes("cfg3 data (200MHz/400k/3.3V/stream)", out, en, exp, en);
        free(exp);
    }
    {
        atk_config_t bad = {7, 1000, 0, 1.5, true, false};
        check("unsupported rate rejected", atk_build_param_setting(out, &bad) == 0);
        check("rate index lookup", atk_rate_index(25) == 6 &&
                                   atk_rate_index(200) == 10 &&
                                   atk_rate_index(3) == -1);
    }
    {
        int thresholds_ok = 1;
        for (int tenths = -50; tenths <= 50; ++tenths) {
            atk_config_t cfg = {10, 400000, 0, tenths / 10.0, true, true};
            const unsigned expected = tenths < 0 ?
                                      (unsigned)(-tenths) | 0x80u :
                                      (unsigned)tenths;
            if (atk_build_param_setting(out, &cfg) != ATK_PARAM_SETTING_LEN ||
                    out[1] != expected) {
                thresholds_ok = 0;
            }
        }
        check("all 101 UI threshold values encode in 0.1V steps", thresholds_ok);
    }
}

static void test_framed(void)
{
    static uint8_t frame[8192];
    size_t en, n;
    uint8_t *exp, *data;

    printf("[framed commands]\n");
    data = load("cfg_data_1.bin", &en);
    exp = load("cfg_frame_1.bin", &en);
    n = atk_build_framed(frame, sizeof(frame), ATK_CMD_PARAM_SETTING, data, 13);
    check_bytes("0x11 framed (interleaved, 2048 B)", frame, n, exp, en);
    free(data);
    free(exp);

    data = load("trig_data_1.bin", &en);
    exp = load("trig_frame_1.bin", &en);
    n = atk_build_framed(frame, sizeof(frame), ATK_CMD_SIMPLE_TRIGGER, data, 9);
    check_bytes("0x12 framed (interleaved, 2048 B)", frame, n, exp, en);
    free(data);
    free(exp);

    data = load("pwm_data_1.bin", &en);
    exp = load("pwm_frame_1.bin", &en);
    n = atk_build_framed(frame, sizeof(frame), ATK_CMD_PWM, data, 9);
    check_bytes("0x17 framed (interleaved, 2048 B)", frame, n, exp, en);
    free(data);
    free(exp);

    /* Structural check of a no-data framed command (0x10): deinterleave
     * and verify header, length byte, terminator and CRC placement. */
    n = atk_build_get_device_data(frame, sizeof(frame));
    check("0x10 framed length is 2048", n == 2048);
    if (n == 2048) {
        static uint8_t plain[2048];
        uint32_t crc_stored, crc_calc;
        check("0x10 deinterleave ok", atk_deinterleave(frame, plain, 2048) == 0);
        check("0x10 header", plain[8] == 0x0A && plain[9] == 0x10 &&
                             plain[10] == 0x01 && plain[11] == 0x0B);
        crc_stored = (uint32_t)plain[12] | ((uint32_t)plain[13] << 8) |
                     ((uint32_t)plain[14] << 16) | ((uint32_t)plain[15] << 24);
        crc_calc = atk_crc32(plain + 9, 2);
        check("0x10 crc placement", crc_stored == crc_calc);
    }
}

static void test_trigger(void)
{
    uint8_t out[ATK_TRIGGER_PAYLOAD_LEN];
    size_t en;
    uint8_t *exp;
    atk_trig_type_t types[ATK_CHANNELS];
    int i;

    printf("[0x12 trigger payload]\n");
    for (i = 0; i < ATK_CHANNELS; i++) {
        types[i] = ATK_TRIG_NONE;
    }
    types[0] = ATK_TRIG_RISING;
    types[3] = ATK_TRIG_FALLING;
    types[15] = ATK_TRIG_ANY;
    exp = load("trig_data_1.bin", &en);
    check("trig1 build ok", atk_build_trigger(out, types, true) == en);
    check_bytes("trig1 (ch0 R, ch3 F, ch15 X, immediate)", out, en, exp, en);
    free(exp);

    for (i = 0; i < ATK_CHANNELS; i++) {
        types[i] = ATK_TRIG_NONE;
    }
    types[1] = ATK_TRIG_HIGH;
    types[2] = ATK_TRIG_LOW;
    exp = load("trig_data_2.bin", &en);
    check("trig2 build ok", atk_build_trigger(out, types, false) == en);
    check_bytes("trig2 (ch1 high, ch2 low, wait)", out, en, exp, en);
    free(exp);
}

static void test_pwm(void)
{
    uint8_t out[ATK_PWM_START_LEN];
    uint8_t stop[ATK_PWM_STOP_LEN];
    size_t en;
    uint8_t *exp;

    printf("[0x17 PWM payloads]\n");
    exp = load("pwm_data_1.bin", &en);
    check("pwm1 build ok", atk_build_pwm_start(out, 0, 1000, 50.0) == en);
    check_bytes("pwm1 (PWM0 1kHz 50%)", out, en, exp, en);
    free(exp);

    exp = load("pwm_data_2.bin", &en);
    check("pwm2 build ok", atk_build_pwm_start(out, 1, 440, 33.3) == en);
    check_bytes("pwm2 (PWM1 440Hz 33.3%)", out, en, exp, en);
    free(exp);

    check("pwm stop encodings",
          atk_build_pwm_stop(stop, 0) == 1 && stop[0] == 0x10 &&
          atk_build_pwm_stop(stop, 1) == 1 && stop[0] == 0x20);
    check("pwm invalid hz rejected", atk_build_pwm_start(out, 0, 0, 50.0) == 0);
}

static void test_raw(void)
{
    uint8_t out[ATK_RAW_CMD_SIZE];
    size_t en;
    uint8_t *exp = load("raw_wake.bin", &en);

    printf("[raw commands]\n");
    check("wake build ok", atk_build_wake(out) == en);
    check_bytes("wake (0x0A 0x87 0x01, 512 B)", out, en, exp, en);
    free(exp);
}

/* ---------------- Interleave ---------------- */
static void test_interleave(void)
{
    size_t in_len, out_len;
    uint8_t *in = load("il_in_1.bin", &in_len);
    uint8_t *want = load("il_out_1.bin", &out_len);
    uint8_t *buf = (uint8_t *)malloc(in_len);
    uint8_t *back = (uint8_t *)malloc(in_len);

    printf("[interleave / deinterleave]\n");
    check("interleave rc", atk_interleave(in, buf, in_len) == 0);
    check_bytes("interleave matches reference", buf, in_len, want, out_len);
    check("deinterleave rc", atk_deinterleave(want, back, out_len) == 0);
    check_bytes("deinterleave of reference output", back, out_len, in, in_len);
    memset(buf, 0, in_len);
    check("round trip rc",
          atk_interleave(in, buf, in_len) == 0 &&
          atk_deinterleave(buf, back, in_len) == 0);
    check_bytes("interleave->deinterleave round trip", back, in_len, in, in_len);
    check("non-multiple length rejected", atk_interleave(in, buf, 1000) == -1);
    free(in);
    free(want);
    free(buf);
    free(back);
}

/* ---------------- RLE ---------------- */
static void test_rle(void)
{
    static const char *cases[4][2] = {
        {"rle_pay_1.bin", "rle_exp_1.bin"},
        {"rle_pay_2.bin", "rle_exp_2.bin"},
        {"rle_pay_3.bin", "rle_exp_3.bin"},
        {"rle_pay_4.bin", "rle_exp_4.bin"},
    };
    int i;

    printf("[RLE expansion]\n");
    for (i = 0; i < 4; i++) {
        size_t pn, en;
        uint8_t *pay = load(cases[i][0], &pn);
        uint8_t *exp = load(cases[i][1], &en);
        uint8_t *out = (uint8_t *)malloc(en > 0 ? en : 1);
        char name[96];

        snprintf(name, sizeof(name), "case %d expanded size", i + 1);
        check(name, atk_rle_expanded_size(pay, pn) == en);
        snprintf(name, sizeof(name), "case %d expand bytes", i + 1);
        check(name, atk_rle_expand(pay, pn, out, en) == en &&
                    (en == 0 || memcmp(out, exp, en) == 0));
        if (en > 0) {
            snprintf(name, sizeof(name), "case %d overflow reported", i + 1);
            check(name, atk_rle_expand(pay, pn, out, en - 1) == (size_t)-1);
        }
        free(pay);
        free(exp);
        free(out);
    }
}

/* ---------------- Response stream ---------------- */
static void check_stream_result(const char *tag, atk_capture_t *c,
                                const uint8_t *ch0, size_t ch0_len,
                                const uint8_t *ch1, size_t ch1_len)
{
    char name[96];
    int k, amounts_ok = c->has_info_amounts;

    snprintf(name, sizeof(name), "%s: order counts", tag);
    check(name, c->data_frames == 2 && c->progress_frames == 1 &&
                c->info_frames == 1 && c->ack_frames == 1 &&
                c->complete_frames == 1 && c->frames_total == 6);
    snprintf(name, sizeof(name), "%s: ch0 bytes", tag);
    check(name, atk_capture_channel_bytes(c, 0) == ch0_len &&
                memcmp(c->chan[0], ch0, ch0_len) == 0);
    snprintf(name, sizeof(name), "%s: ch1 bytes", tag);
    check(name, atk_capture_channel_bytes(c, 1) == ch1_len &&
                memcmp(c->chan[1], ch1, ch1_len) == 0);
    snprintf(name, sizeof(name), "%s: trig offset", tag);
    check(name, c->has_trig_offset && c->trig_offset == STREAM_TRIG_OFFSET);
    for (k = 0; k < ATK_CHANNELS; k++) {
        if (c->info_amount[k] != STREAM_INFO_AMOUNT) {
            amounts_ok = 0;
        }
    }
    snprintf(name, sizeof(name), "%s: info amounts", tag);
    check(name, amounts_ok);
    snprintf(name, sizeof(name), "%s: ack payload", tag);
    check(name, c->ack_len == 4 && c->ack[0] == 0xFF && c->ack[1] == 0x00 &&
                c->ack[2] == 0x11 && c->ack[3] == 0x03);
    snprintf(name, sizeof(name), "%s: complete + no error", tag);
    check(name, c->complete && !c->error);
}

static void test_stream(void)
{
    size_t sn, e0n, e1n;
    uint8_t *stream = load("stream_1.bin", &sn);
    uint8_t *ch0 = load("stream_ch0_exp.bin", &e0n);
    uint8_t *ch1 = load("stream_ch1_exp.bin", &e1n);
    atk_capture_t cap;
    size_t i;

    printf("[response stream: plain feed]\n");
    if (!atk_capture_init(&cap, false, NULL)) {
        check("capture init", 0);
        return;
    }
    atk_capture_feed(&cap, stream, sn);
    check_stream_result("whole", &cap, ch0, e0n, ch1, e1n);
    atk_capture_destroy(&cap);

    printf("[response stream: byte-by-byte feed]\n");
    if (!atk_capture_init(&cap, false, NULL)) {
        check("capture init", 0);
        return;
    }
    for (i = 0; i < sn; i++) {
        atk_capture_feed(&cap, stream + i, 1);
    }
    check_stream_result("bytewise", &cap, ch0, e0n, ch1, e1n);
    atk_capture_destroy(&cap);

    printf("[response stream: interleaved 2048 B record]\n");
    {
        size_t iln;
        uint8_t *il = load("stream_1_il.bin", &iln);
        atk_rx_t rx;
        if (!atk_rx_init(&rx, false, NULL)) {
            check("rx init", 0);
            return;
        }
        atk_rx_feed_record(&rx, il, iln);
        check_stream_result("record", &rx.cap, ch0, e0n, ch1, e1n);
        atk_rx_destroy(&rx);
        free(il);
    }

    printf("[response stream: short record stays raw]\n");
    {
        size_t shn;
        uint8_t *sh = load("stream_short.bin", &shn);
        atk_rx_t rx;
        if (!atk_rx_init(&rx, false, NULL)) {
            check("rx init", 0);
            return;
        }
        atk_rx_feed_record(&rx, sh, shn);
        check("short: ack + complete parsed raw",
              rx.cap.ack_frames == 1 && rx.cap.complete_frames == 1 &&
              rx.cap.complete && rx.cap.data_frames == 0);
        atk_rx_destroy(&rx);
        free(sh);
    }

    printf("[response stream: RLE mode]\n");
    {
        size_t rn, ren;
        uint8_t *rs = load("stream_rle.bin", &rn);
        uint8_t *rexp = load("stream_rle_ch_exp.bin", &ren);
        if (!atk_capture_init(&cap, true, NULL)) {
            check("capture init", 0);
            return;
        }
        atk_capture_feed(&cap, rs, rn);
        check("rle stream: ch2 expanded",
              atk_capture_channel_bytes(&cap, 2) == ren &&
              memcmp(cap.chan[2], rexp, ren) == 0);
        check("rle stream: pair count", cap.rle_pairs == STREAM_RLE_PAIRS);
        check("rle stream: wire bytes", cap.wire_bytes == STREAM_RLE_WIRE);
        check("rle stream: complete", cap.complete && !cap.error);
        atk_capture_destroy(&cap);
        free(rs);
        free(rexp);
    }

    free(stream);
    free(ch0);
    free(ch1);
}

int main(void)
{
    test_crc();
    test_param_setting();
    test_framed();
    test_trigger();
    test_pwm();
    test_raw();
    test_interleave();
    test_rle();
    test_stream();

    printf("\n==========================================\n");
    printf("PASS %d / FAIL %d\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
