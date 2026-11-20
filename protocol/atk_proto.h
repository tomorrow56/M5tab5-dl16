/*
 * atk_proto.h - ATK-Logic (ALIENTEK DL16) USB wire protocol:
 * command builders, 2048-byte block interleave, RLE expansion.
 *
 * Clean-room C implementation written from the documented byte
 * formats in atk-logic/PROTOCOL-NOTES.md (hardware-verified against
 * the vendor's published host software behaviour). No ESP-IDF
 * dependencies; only the C standard library.
 *
 * Wire summary:
 *   Device: USB VID 0x1A86 / PID 0xFFCC, interface 0,
 *           bulk OUT endpoint 0x02, bulk IN endpoint 0x81, 512 B packets.
 *   Raw command (to MCU): 512 bytes, [0x0A][code][data...] zero padded.
 *   Framed command: payload = [code][len(data)+1][data...];
 *           frame = [8 x 0x00][0x0A][payload][0x0B][CRC32-LE(payload)],
 *           zero padded to a multiple of 2048 bytes, then interleaved.
 *   Response frames: [0x0A][order][len 2B LE][data][0x00][0x0B].
 */
#ifndef ATK_PROTO_H
#define ATK_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- Device identity / endpoints ---------------- */
#define ATK_USB_VID 0x1A86
#define ATK_USB_PID 0xFFCC
#define ATK_EP_OUT 0x02
#define ATK_EP_IN 0x81

#define ATK_CHANNELS 16
#define ATK_BLOCK_SIZE 2048u /* interleave block */
#define ATK_RAW_CMD_SIZE 512u

/* ---------------- Command codes ---------------- */
/* Raw commands (512 B, recognised by the MCU directly). */
#define ATK_RAW_ENTER_BOOTLOADER 0x80
#define ATK_RAW_GET_MCU_VERSION 0x81
#define ATK_RAW_SET_RESET_STATE 0x87 /* + 1 data byte: 1 = wake FPGA, 0 = sleep */
#define ATK_RAW_GET_RESET_STATE 0x88
/* 0x82..0x86 are firmware-upgrade commands: do not use. */

/* Framed commands (CRC + interleave). */
#define ATK_CMD_GET_DEVICE_DATA 0x10
#define ATK_CMD_PARAM_SETTING 0x11
#define ATK_CMD_SIMPLE_TRIGGER 0x12
#define ATK_CMD_STOP 0x15
#define ATK_CMD_PWM 0x17
#define ATK_CMD_EXIT 0x18

/* 0x11 flags byte. */
#define ATK_FLAG_BUFFER 0x80 /* bit7: Buffer mode */
#define ATK_FLAG_RLE 0x40    /* bit6: RLE-compressed sample payloads */

/* Sample-rate table in MHz; the on-wire hzIndex is (index + 1), 1..11. */
extern const uint32_t atk_rates_mhz[11];
#define ATK_RATE_COUNT 11

/* ---------------- Raw command builder ---------------- */
/*
 * Build a 512-byte raw command: [0x0A][code][data...] zero padded.
 * Returns ATK_RAW_CMD_SIZE, or 0 if data does not fit.
 */
size_t atk_build_raw(uint8_t out[ATK_RAW_CMD_SIZE], uint8_t code,
                     const uint8_t *data, size_t data_len);

/* Convenience: wake the FPGA before a capture (raw 0x87, state 1). */
size_t atk_build_wake(uint8_t out[ATK_RAW_CMD_SIZE]);

/* ---------------- Framed command builder ---------------- */
/*
 * Build a complete framed command, ready to send on EP OUT:
 * payload + header + CRC, zero padded to a 2048 multiple, interleaved.
 * data_len must be <= 254 (the payload length byte holds data_len + 1).
 * Returns the total byte count (a multiple of 2048), or 0 on error
 * (including insufficient out_cap).
 */
size_t atk_build_framed(uint8_t *out, size_t out_cap, uint8_t code,
                        const uint8_t *data, size_t data_len);

/* Convenience wrappers around atk_build_framed(). */
size_t atk_build_get_device_data(uint8_t *out, size_t out_cap);
size_t atk_build_stop(uint8_t *out, size_t out_cap);
size_t atk_build_exit(uint8_t *out, size_t out_cap);

/* ---------------- 0x11 capture configuration ---------------- */
typedef struct {
    uint32_t rate_mhz;      /* one of atk_rates_mhz[] */
    uint32_t depth;         /* samples per channel */
    uint32_t trigger_depth; /* samples; 0 means "depth / 2" (reference default) */
    double threshold_v;     /* threshold voltage, sign allowed (-5..+5 V range) */
    bool buffer_mode;       /* true: Buffer mode (flags bit7) */
    bool rle;               /* true: RLE compression (flags bit6) */
} atk_config_t;

#define ATK_PARAM_SETTING_LEN 13

/* Index (0-based) of rate_mhz in atk_rates_mhz[], or -1 if unsupported. */
int atk_rate_index(uint32_t rate_mhz);

/*
 * Build the 13-byte 0x11 data block ("setArray"):
 *   [0]    flags (ATK_FLAG_BUFFER / ATK_FLAG_RLE)
 *   [1]    threshold: bit7 = negative, low 7 bits = |V| * 10 (rounded)
 *   [2]    hzIndex + 1
 *   [3..7] depth, 5-byte little endian (unit: samples)
 *   [8..12] trigger depth, 5-byte little endian
 * Returns ATK_PARAM_SETTING_LEN, or 0 if rate_mhz is unsupported.
 */
size_t atk_build_param_setting(uint8_t out[ATK_PARAM_SETTING_LEN],
                               const atk_config_t *cfg);

/* ---------------- 0x12 trigger payload ---------------- */
/*
 * Trigger type per channel. Encoding follows the vendor's
 * triggerStringToByte semantics (PROTOCOL-NOTES.md section 3):
 * each payload byte covers one channel pair; the even channel (2k)
 * uses the high nibble bits, the odd channel (2k+1) the low bits:
 *   even: bit7 enable, bit4 rising, bit5 falling, bit6 high level
 *   odd:  bit3 enable, bit0 rising, bit1 falling, bit2 high level
 * A low-level trigger sets only the enable bit.
 * ATK_TRIG_ANY sets rising|falling|high (the reference "X" type);
 * ATK_TRIG_BOTH_EDGES sets rising|falling only (the vendor "C" type).
 */
typedef enum {
    ATK_TRIG_NONE = 0,
    ATK_TRIG_RISING,
    ATK_TRIG_FALLING,
    ATK_TRIG_HIGH,
    ATK_TRIG_LOW,
    ATK_TRIG_ANY,
    ATK_TRIG_BOTH_EDGES
} atk_trig_type_t;

#define ATK_TRIGGER_PAYLOAD_LEN 9 /* 8 pair bytes + 1 immediate flag */

/*
 * Build the 9-byte 0x12 payload: 8 channel-pair bytes plus a final
 * flag byte (0x01 = capture immediately, 0x00 = wait for trigger).
 * Returns ATK_TRIGGER_PAYLOAD_LEN.
 */
size_t atk_build_trigger(uint8_t out[ATK_TRIGGER_PAYLOAD_LEN],
                         const atk_trig_type_t types[ATK_CHANNELS],
                         bool immediate);

/* ---------------- 0x17 PWM control (built-in output) ---------------- */
#define ATK_PWM_START_LEN 9
#define ATK_PWM_STOP_LEN 1

/*
 * Build the 0x17 data block to start a PWM output.
 *   index: 0 or 1 (PWM0 / PWM1)
 *   hz:    1..200000000
 *   duty_pct: clamped to 0..100; 0% gives a constant low level.
 * Layout: [0x11 or 0x21][maxHz 4B LE][dutyCnt 4B LE], where
 *   maxHz   = round(200000000 / hz)
 *   dutyCnt = round(maxHz * duty_pct / 100)
 * Returns ATK_PWM_START_LEN, or 0 on invalid arguments.
 */
size_t atk_build_pwm_start(uint8_t out[ATK_PWM_START_LEN], int index,
                           uint32_t hz, double duty_pct);

/* Build the 0x17 data block to stop a PWM output ([0x10] / [0x20]). */
size_t atk_build_pwm_stop(uint8_t out[ATK_PWM_STOP_LEN], int index);

/* ---------------- Interleave / deinterleave ---------------- */
/*
 * The device interleaves every 2048-byte block into 4 lanes of 512 B:
 *   out[lane*512 + 2j + k] = src[(4j + lane)*2 + k]   (j = 0..255, k = 0..1)
 * Applied to framed commands on send and to response blocks of
 * >= 2048 bytes on receive. Short responses (< 2048 B) are NOT
 * interleaved. len must be a multiple of 2048.
 * Returns 0 on success, -1 on bad arguments. src and dst must not overlap.
 */
int atk_interleave(const uint8_t *src, uint8_t *dst, size_t len);
int atk_deinterleave(const uint8_t *src, uint8_t *dst, size_t len);

/* ---------------- RLE (flags bit6) ---------------- */
/*
 * In RLE mode an order-1 payload is [channel][reserved] followed by
 * (count, value) byte pairs: the sample byte `value` is repeated
 * `count` times (count unit = bytes = 8 samples; count 0 produces
 * nothing). A trailing odd byte is ignored.
 *
 * atk_rle_expanded_size() returns the expanded byte count for a
 * payload (0 if the payload has no complete pair / is too short).
 * atk_rle_expand() writes the expanded bytes; it returns the number
 * of bytes written, or (size_t)-1 if out_cap is too small (call
 * atk_rle_expanded_size() first).
 */
size_t atk_rle_expanded_size(const uint8_t *payload, size_t len);
size_t atk_rle_expand(const uint8_t *payload, size_t len,
                      uint8_t *out, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* ATK_PROTO_H */
