/*
 * atk_crc.h - ATK-Logic (ALIENTEK DL16) vendor CRC32 variant.
 *
 * Clean-room implementation from the documented wire format
 * (see atk-logic/PROTOCOL-NOTES.md section 1.3):
 *   reflected polynomial 0xEDB88320, initial value 0,
 *   final XOR 0xFFFFFFFF.
 * This is NOT the zlib CRC32 (which uses init 0xFFFFFFFF).
 */
#ifndef ATK_CRC_H
#define ATK_CRC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Compute the vendor CRC32 over data[0..len). */
uint32_t atk_crc32(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* ATK_CRC_H */
