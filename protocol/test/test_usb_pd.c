#include "usb_pd_decode.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t trace[1000000];
static uint32_t samples;
static uint32_t sample_rate;
static uint32_t baud_rate;
static uint32_t origin;
static uint32_t halves;
static unsigned voltage;
static bool jitter;
static uint32_t packet_start;
static uint32_t header_end;
static uint32_t crc_end;

static const uint8_t CODES[] = {
    30, 9, 20, 21, 10, 11, 14, 15, 18, 19, 22, 23, 26, 27, 28, 29,
};
static const uint8_t SETS[][4] = {
    {24, 24, 24, 17}, {24, 24, 6, 6}, {24, 6, 24, 6},
    {24, 25, 25, 6}, {24, 25, 6, 17}, {7, 7, 7, 25}, {7, 24, 7, 6},
};

static void hold_until(uint32_t end)
{
    assert(end < sizeof(trace) * 8u);
    while (samples < end) {
        if (voltage != 0u) {
            trace[samples / 8u] |= (uint8_t)(1u << (samples % 8u));
        }
        ++samples;
    }
}

static void half(void)
{
    ++halves;
    uint32_t end = origin + (uint32_t)(((uint64_t)halves * sample_rate +
                            baud_rate) / (2u * baud_rate));
    if (jitter && (halves % 3u) == 0u) {
        ++end;
    }
    hold_until(end);
}

static void bit(unsigned value)
{
    voltage ^= 1u;
    half();
    voltage ^= value;
    half();
}

static void symbol(unsigned code)
{
    for (unsigned i = 0; i < 5u; ++i) {
        bit((code >> i) & 1u);
    }
}

static void byte(uint8_t value)
{
    symbol(CODES[value & 15u]);
    symbol(CODES[value >> 4u]);
}

static uint32_t reference_crc(const uint8_t *bytes, size_t length)
{
    uint32_t value = UINT32_MAX;
    for (size_t i = 0; i < length; ++i) {
        for (unsigned b = 0; b < 8u; ++b) {
            const unsigned feedback = (value >> 31u) ^
                                      ((bytes[i] >> b) & 1u);
            value <<= 1u;
            if (feedback != 0u) {
                value ^= UINT32_C(0x04c11db7);
            }
        }
    }
    uint32_t reversed = 0;
    for (unsigned b = 0; b < 32u; ++b) {
        reversed = (reversed << 1u) | ((value >> b) & 1u);
    }
    return ~reversed;
}

static void begin(unsigned set)
{
    origin = samples;
    halves = 0;
    for (unsigned i = 0; i < 64u; ++i) {
        bit(i & 1u);
    }
    packet_start = samples;
    for (unsigned i = 0; i < 4u; ++i) {
        symbol(SETS[set][i]);
    }
}

static void end_packet(void)
{
    voltage ^= 1u;
    hold_until(samples + sample_rate / 10000u);
}

static void message(unsigned set, uint16_t header, const uint8_t *payload,
                    size_t size, bool corrupt_crc, unsigned eop)
{
    uint8_t raw[2 + USB_PD_MAX_PAYLOAD];
    raw[0] = (uint8_t)header;
    raw[1] = (uint8_t)(header >> 8u);
    if (size != 0u) {
        memcpy(raw + 2, payload, size);
    }
    uint32_t crc = reference_crc(raw, size + 2u);
    if (header == 0x0161u && size == 0u) {
        assert(crc == UINT32_C(0x4a38788f));
    }
    if (header == 0x1161u && size == 4u) {
        assert(crc == UINT32_C(0x20c4306e));
    }
    crc ^= corrupt_crc ? 1u : 0u;
    begin(set);
    byte(raw[0]);
    byte(raw[1]);
    header_end = samples;
    for (size_t i = 0; i < size; ++i) {
        byte(payload[i]);
    }
    for (unsigned i = 0; i < 4u; ++i) {
        byte((uint8_t)(crc >> (8u * i)));
    }
    crc_end = samples;
    symbol(eop);
    end_packet();
}

static void reset(uint32_t rate, uint32_t baud, unsigned initial, bool noise)
{
    memset(trace, 0, sizeof(trace));
    samples = 0;
    sample_rate = rate;
    baud_rate = baud;
    voltage = initial;
    jitter = noise;
    hold_until(rate / 10000u + 7u);
}

static void check_messages(void)
{
    static const uint32_t rates[] = {3000000, 10000000, 25000000, 200000000};
    static const uint32_t bauds[] = {270000, 300000, 330000};
    const uint8_t pdo[] = {0x2c, 0x91, 0x01, 0x00};
    usb_pd_frame_t frames[8];
    unsigned cases = 0;
    for (size_t r = 0; r < sizeof(rates) / sizeof(rates[0]); ++r) {
        for (size_t b = 0; b < sizeof(bauds) / sizeof(bauds[0]); ++b) {
            for (unsigned polarity = 0; polarity < 2u; ++polarity) {
                for (unsigned set = 0; set < 5u; ++set) {
                    reset(rates[r], bauds[b], polarity, true);
                    message(set, 0x1161, pdo, sizeof(pdo), false, 13);
                    const uint32_t first = packet_start;
                    message(set, 0x0161, NULL, 0, false, 13);
                    assert(usb_pd_decode(trace, samples, sample_rate,
                                         frames, 8) == 2);
                    assert(frames[0].ordered_set == (usb_pd_ordered_set_t)set);
                    assert(frames[0].start_sample == first);
                    assert(frames[0].status == USB_PD_OK);
                    assert(frames[0].header_valid && frames[0].header == 0x1161);
                    assert(frames[0].payload_bytes == sizeof(pdo));
                    assert(memcmp(frames[0].payload, pdo, sizeof(pdo)) == 0);
                    assert(frames[0].crc_received == UINT32_C(0x20c4306e));
                    assert(frames[1].status == USB_PD_OK);
                    assert(frames[1].header == 0x0161);
                    assert(frames[1].payload_bytes == 0);
                    assert(frames[1].crc_expected == UINT32_C(0x4a38788f));
                    assert(usb_pd_decode(trace, samples, sample_rate,
                                         frames, 1) == 1);
                    ++cases;
                }
            }
        }
    }
    printf("USB PD: %u rate/baud/polarity/SOP cases passed\n", cases);
}

static void check_errors(void)
{
    usb_pd_frame_t frames[4];
    reset(10000000, 300000, 0, false);
    message(0, 0x0161, NULL, 0, true, 13);
    message(0, 0x0161, NULL, 0, false, 30);
    message(0, 0x0161, NULL, 0, false, 13);
    assert(usb_pd_decode(trace, samples, sample_rate, frames, 4) == 3);
    assert(frames[0].status == USB_PD_BAD_CRC);
    assert(frames[1].status == USB_PD_BAD_EOP);
    assert(frames[2].status == USB_PD_OK);
    assert(usb_pd_decode(trace, header_end, sample_rate, frames, 4) == 3);
    assert(frames[2].status == USB_PD_TRUNCATED);
    assert(usb_pd_decode(trace, crc_end, sample_rate, frames, 4) == 3);
    assert(frames[2].status == USB_PD_TRUNCATED);

    reset(10000000, 300000, 1, false);
    begin(0);
    symbol(0);
    end_packet();
    begin(0);
    symbol(13);
    end_packet();
    message(0, 0x0161, NULL, 0, false, 13);
    assert(usb_pd_decode(trace, samples, sample_rate, frames, 4) == 3);
    assert(frames[0].status == USB_PD_BAD_SYMBOL);
    assert(frames[1].status == USB_PD_BAD_LENGTH);
    assert(frames[2].status == USB_PD_OK);

    reset(10000000, 300000, 0, false);
    begin(0);
    byte(0x61);
    voltage ^= 1u;
    hold_until(samples + 2u);
    voltage ^= 1u;
    hold_until(samples + 40u);
    message(0, 0x0161, NULL, 0, false, 13);
    assert(usb_pd_decode(trace, samples, sample_rate, frames, 4) == 2);
    assert(frames[0].status == USB_PD_BAD_TIMING);
    assert(frames[1].status == USB_PD_OK);
}

static void check_extended(void)
{
    uint8_t extended[USB_PD_MAX_PAYLOAD] = {0x04, 0x01};
    for (size_t i = 2; i < sizeof(extended); ++i) {
        extended[i] = (uint8_t)i;
    }
    usb_pd_frame_t frames[4];
    reset(25000000, 300000, 0, true);
    message(0, 0x80a1, extended, sizeof(extended), false, 13);
    const uint8_t chunk[] = {0x01, 0x80, 0x55, 0x00};
    message(1, 0x90a1, chunk, sizeof(chunk), false, 13);
    assert(usb_pd_decode(trace, samples, sample_rate, frames, 4) == 2);
    assert(frames[0].status == USB_PD_OK);
    assert(frames[0].payload_bytes == sizeof(extended));
    assert(memcmp(frames[0].payload, extended, sizeof(extended)) == 0);
    assert(frames[1].status == USB_PD_OK);
    assert(frames[1].payload_bytes == sizeof(chunk));
    assert(memcmp(frames[1].payload, chunk, sizeof(chunk)) == 0);
    reset(10000000, 300000, 0, false);
    const uint8_t oversized[] = {0xff, 0x01};
    message(0, 0x80a1, oversized, 2, false, 13);
    assert(usb_pd_decode(trace, samples, sample_rate, frames, 4) == 1);
    assert(frames[0].status == USB_PD_BAD_LENGTH);
}

static void check_resets_and_inputs(void)
{
    usb_pd_frame_t frames[4];
    reset(10000000, 300000, 0, false);
    begin(5);
    end_packet();
    begin(6);
    end_packet();
    assert(usb_pd_decode(trace, samples, sample_rate, frames, 4) == 2);
    assert(frames[0].ordered_set == USB_PD_HARD_RESET);
    assert(frames[1].ordered_set == USB_PD_CABLE_RESET);
    assert(frames[0].status == USB_PD_OK && !frames[0].header_valid);
    assert(frames[1].status == USB_PD_OK && !frames[1].header_valid);
    assert(usb_pd_decode(NULL, samples, sample_rate, frames, 4) == 0);
    assert(usb_pd_decode(trace, samples, sample_rate, NULL, 4) == 0);
    assert(usb_pd_decode(trace, samples, sample_rate, frames, 0) == 0);
    assert(usb_pd_decode(trace, samples, 1000000, frames, 4) == 0);
    assert(usb_pd_decode(trace, 0, sample_rate, frames, 4) == 0);
    assert(usb_pd_decode(trace, 1, sample_rate, frames, 4) == 0);
    memset(trace, 0xff, 128);
    assert(usb_pd_decode(trace, 1024, sample_rate, frames, 4) == 0);
    memset(trace, 0, 128);
    assert(usb_pd_decode(trace, 1024, sample_rate, frames, 4) == 0);
    assert(strcmp(usb_pd_message_name(0x0161), "GoodCRC") == 0);
    assert(strcmp(usb_pd_message_name(0x1161), "Source_Capabilities") == 0);
    assert(strcmp(usb_pd_message_name(0x80a1), "Extended") == 0);
    assert(strcmp(usb_pd_status_name(USB_PD_BAD_CRC), "CRC ERROR") == 0);
    assert(strcmp(usb_pd_ordered_set_name(USB_PD_CABLE_RESET),
                  "Cable Reset") == 0);
}

static void check_bounds_and_recovery(void)
{
    uint8_t payload[28];
    for (size_t i = 0; i < sizeof(payload); ++i) {
        payload[i] = (uint8_t)(i * 17u);
    }
    usb_pd_frame_t frames[2];
    reset(3000000, 300000, 0, false);
    message(0, 0x7161, payload, sizeof(payload), false, 13);
    const uint32_t first = packet_start;
    frames[1].header = 0xbeef;
    assert(usb_pd_decode(trace, samples, sample_rate, frames, 1) == 1);
    assert(frames[1].header == 0xbeef);
    assert(frames[0].status == USB_PD_OK);
    assert(frames[0].payload_bytes == sizeof(payload));
    assert(memcmp(frames[0].payload, payload, sizeof(payload)) == 0);
    const uint32_t skip = (first - 400u) / 8u;
    assert(usb_pd_decode(trace + skip, samples - 8u * skip, sample_rate,
                         frames, 1) == 1);
    assert(frames[0].start_sample == first - 8u * skip);
    assert(frames[0].status == USB_PD_OK);
    const uint32_t no_preamble = (first + 80u) / 8u;
    assert(usb_pd_decode(trace + no_preamble, samples - 8u * no_preamble,
                         sample_rate, frames, 1) == 0);
    for (uint32_t end = first; end < header_end; end += 7u) {
        const size_t count = usb_pd_decode(trace, end, sample_rate, frames, 1);
        assert(count <= 1u);
        if (count != 0u) {
            assert(frames[0].status == USB_PD_TRUNCATED);
        }
    }
    uint32_t random = 1;
    for (unsigned iteration = 0; iteration < 200u; ++iteration) {
        for (size_t i = 0; i < 256u; ++i) {
            random = random * UINT32_C(1664525) + UINT32_C(1013904223);
            trace[i] = (uint8_t)(random >> 24u);
        }
        frames[1].header = 0xbeef;
        assert(usb_pd_decode(trace, 2048, 10000000, frames, 1) <= 1u);
        assert(frames[1].header == 0xbeef);
    }
}

int main(void)
{
    check_messages();
    check_errors();
    check_extended();
    check_resets_and_inputs();
    check_bounds_and_recovery();
    puts("USB PD: CRC vectors, errors/recovery, extended, resets and bounds passed");
    return 0;
}
