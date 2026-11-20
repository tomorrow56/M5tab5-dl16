/*
 * atk_crc.c - vendor CRC32 variant (reflected, poly 0xEDB88320,
 * init 0, final XOR 0xFFFFFFFF). Bitwise implementation; the CRC is
 * only ever computed over short command payloads (tens of bytes),
 * so a lookup table is unnecessary.
 */
#include "atk_crc.h"

uint32_t atk_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0;
    size_t i;
    int bit;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (bit = 0; bit < 8; bit++) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFu;
}
