#include "usb_pd_decode.h"

#include <string.h>

#define PD_BAUD 300000u
#define PD_RAW_BYTES (2u + USB_PD_MAX_PAYLOAD + 4u)

static const uint8_t DATA_CODES[16] = {
    0x1e, 0x09, 0x14, 0x15, 0x0a, 0x0b, 0x0e, 0x0f,
    0x12, 0x13, 0x16, 0x17, 0x1a, 0x1b, 0x1c, 0x1d,
};

static const uint8_t ORDERED_SETS[7][4] = {
    {0x18, 0x18, 0x18, 0x11},
    {0x18, 0x18, 0x06, 0x06},
    {0x18, 0x06, 0x18, 0x06},
    {0x18, 0x19, 0x19, 0x06},
    {0x18, 0x19, 0x06, 0x11},
    {0x07, 0x07, 0x07, 0x19},
    {0x07, 0x18, 0x07, 0x06},
};

typedef struct {
    usb_pd_frame_t frame;
    usb_pd_frame_t *frames;
    size_t count;
    size_t capacity;
    bool active;
    uint32_t window;
    uint32_t starts[20];
    bool preamble[20];
    unsigned position;
    unsigned history;
    unsigned alternating;
    unsigned previous_bit;
    uint8_t symbol;
    unsigned symbol_bits;
    bool high_nibble;
    uint8_t raw[PD_RAW_BYTES];
    size_t raw_bytes;
    size_t message_bytes;
} pd_parser_t;

static uint32_t read_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8u) |
           ((uint32_t)data[2] << 16u) | ((uint32_t)data[3] << 24u);
}

static uint32_t packet_crc(const uint8_t *data, size_t bytes)
{
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < bytes; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8u; ++bit) {
            crc = (crc >> 1u) ^ ((crc & 1u) != 0u ?
                                  UINT32_C(0xedb88320) : 0u);
        }
    }
    return ~crc;
}

static void clear_sync(pd_parser_t *parser)
{
    parser->active = false;
    parser->history = 0;
    parser->alternating = 0;
    parser->window = 0;
}

static void finish(pd_parser_t *parser, usb_pd_status_t status,
                   uint32_t end)
{
    parser->frame.status = status;
    parser->frame.end_sample = end;
    if (parser->count < parser->capacity) {
        parser->frames[parser->count++] = parser->frame;
    }
    clear_sync(parser);
}

static void consume_symbol(pd_parser_t *parser, uint32_t end)
{
    const unsigned code = parser->symbol;
    parser->symbol = 0;
    parser->symbol_bits = 0;
    const bool complete = parser->message_bytes != 0u &&
        parser->raw_bytes == parser->message_bytes + 4u &&
        !parser->high_nibble;
    if (code == 0x0du) {
        if (!complete) {
            finish(parser, USB_PD_BAD_LENGTH, end);
            return;
        }
        parser->frame.crc_received =
            read_u32(parser->raw + parser->message_bytes);
        parser->frame.crc_expected =
            packet_crc(parser->raw, parser->message_bytes);
        finish(parser, parser->frame.crc_received ==
                       parser->frame.crc_expected ? USB_PD_OK :
                       USB_PD_BAD_CRC, end);
        return;
    }
    if (complete) {
        finish(parser, USB_PD_BAD_EOP, end);
        return;
    }
    unsigned nibble = 0;
    while (nibble < 16u && DATA_CODES[nibble] != code) {
        ++nibble;
    }
    if (nibble == 16u) {
        finish(parser, USB_PD_BAD_SYMBOL, end);
        return;
    }
    if (parser->raw_bytes >= sizeof(parser->raw)) {
        finish(parser, USB_PD_BAD_LENGTH, end);
        return;
    }
    if (!parser->high_nibble) {
        parser->raw[parser->raw_bytes] = (uint8_t)nibble;
        parser->high_nibble = true;
        return;
    }
    parser->raw[parser->raw_bytes++] |= (uint8_t)(nibble << 4u);
    parser->high_nibble = false;
    if (parser->raw_bytes == 2u) {
        parser->frame.header = (uint16_t)(parser->raw[0] |
                                  ((uint16_t)parser->raw[1] << 8u));
        parser->frame.header_valid = true;
        if ((parser->frame.header & 0x8000u) == 0u) {
            parser->message_bytes = 2u +
                4u * ((parser->frame.header >> 12u) & 7u);
        }
    }
    if (parser->raw_bytes == 4u &&
            (parser->frame.header & 0x8000u) != 0u) {
        const unsigned extended = parser->raw[2] |
                                  ((unsigned)parser->raw[3] << 8u);
        const unsigned size = extended & 0x1ffu;
        const unsigned objects = (parser->frame.header >> 12u) & 7u;
        if (size > 260u || ((extended & 0x8000u) != 0u && objects == 0u)) {
            finish(parser, USB_PD_BAD_LENGTH, end);
            return;
        }
        parser->message_bytes = (extended & 0x8000u) != 0u ?
                                2u + 4u * objects : 4u + size;
    }
    if (parser->raw_bytes > 2u && (parser->message_bytes == 0u ||
            parser->raw_bytes <= parser->message_bytes)) {
        const size_t index = parser->raw_bytes - 3u;
        parser->frame.payload[index] = parser->raw[parser->raw_bytes - 1u];
        parser->frame.payload_bytes = (uint16_t)(index + 1u);
    }
}

static void consume_bit(pd_parser_t *parser, unsigned bit,
                        uint32_t start, uint32_t end)
{
    if (parser->active) {
        parser->symbol |= (uint8_t)(bit << parser->symbol_bits);
        if (++parser->symbol_bits == 5u) {
            consume_symbol(parser, end);
        }
        return;
    }
    parser->starts[parser->position] = start;
    parser->preamble[parser->position] = parser->alternating >= 32u;
    parser->position = (parser->position + 1u) % 20u;
    parser->window = (parser->window >> 1u) | (bit << 19u);
    if (parser->history < 20u) {
        ++parser->history;
    }
    if (parser->alternating != 0u && bit != parser->previous_bit) {
        if (parser->alternating < 64u) {
            ++parser->alternating;
        }
    } else {
        parser->alternating = 1;
    }
    parser->previous_bit = bit;
    if (parser->history < 20u || !parser->preamble[parser->position]) {
        return;
    }
    for (unsigned set = 0; set < 7u; ++set) {
        uint32_t pattern = 0;
        for (unsigned i = 0; i < 4u; ++i) {
            pattern |= (uint32_t)ORDERED_SETS[set][i] << (5u * i);
        }
        if (parser->window == pattern) {
            parser->frame = (usb_pd_frame_t){
                .start_sample = parser->starts[parser->position],
                .ordered_set = (usb_pd_ordered_set_t)set,
            };
            parser->raw_bytes = 0;
            parser->message_bytes = 0;
            parser->symbol_bits = 0;
            parser->symbol = 0;
            parser->high_nibble = false;
            parser->active = true;
            if (set >= (unsigned)USB_PD_HARD_RESET) {
                finish(parser, USB_PD_OK, end);
            }
            return;
        }
    }
}

size_t usb_pd_decode(const uint8_t *cc, uint32_t samples, uint32_t rate,
                     usb_pd_frame_t *frames, size_t capacity)
{
    if (cc == NULL || frames == NULL || capacity == 0u || samples < 2u ||
            rate < USB_PD_MIN_SAMPLE_RATE) {
        return 0;
    }
    pd_parser_t parser = {.frames = frames, .capacity = capacity};
    unsigned previous = cc[0] & 1u;
    bool have_edge = false;
    bool half_bit = false;
    uint32_t edge = 0;
    uint32_t start = 0;
    for (uint32_t i = 1; i < samples && parser.count < capacity; ++i) {
        const unsigned current = ((unsigned)cc[i / 8u] >> (i % 8u)) & 1u;
        if (current == previous) {
            continue;
        }
        previous = current;
        const uint64_t interval = (uint64_t)(i - edge) * PD_BAUD * 100u;
        if (have_edge && interval >= (uint64_t)rate * 30u &&
                interval <= (uint64_t)rate * 70u) {
            if (half_bit) {
                const uint64_t full = (uint64_t)(i - start) * PD_BAUD * 100u;
                if (full >= (uint64_t)rate * 75u &&
                        full <= (uint64_t)rate * 130u) {
                    consume_bit(&parser, 1, start, i);
                } else {
                    if (parser.active) {
                        finish(&parser, USB_PD_BAD_TIMING, i);
                    }
                    clear_sync(&parser);
                }
                half_bit = false;
            } else {
                start = edge;
                half_bit = true;
            }
        } else if (have_edge && !half_bit &&
                   interval >= (uint64_t)rate * 75u &&
                   interval <= (uint64_t)rate * 130u) {
            consume_bit(&parser, 0, edge, i);
        } else {
            if (parser.active) {
                finish(&parser, interval > (uint64_t)rate * 200u ?
                       USB_PD_TRUNCATED : USB_PD_BAD_TIMING, edge);
            }
            clear_sync(&parser);
            half_bit = false;
        }
        edge = i;
        have_edge = true;
    }
    if (parser.active && parser.count < capacity) {
        finish(&parser, USB_PD_TRUNCATED, samples - 1u);
    }
    return parser.count;
}

const char *usb_pd_ordered_set_name(usb_pd_ordered_set_t ordered_set)
{
    static const char *const names[] = {
        "SOP", "SOP'", "SOP''", "SOP' Debug", "SOP'' Debug",
        "Hard Reset", "Cable Reset",
    };
    return (unsigned)ordered_set < 7u ? names[ordered_set] : "Unknown";
}

const char *usb_pd_status_name(usb_pd_status_t status)
{
    static const char *const names[] = {
        "CRC OK", "CRC ERROR", "Invalid 4b5b", "BMC timing error",
        "Truncated", "Length error", "Missing EOP",
    };
    return (unsigned)status < 7u ? names[status] : "Unknown";
}

const char *usb_pd_message_name(uint16_t header)
{
    static const char *const control[] = {
        "Reserved", "GoodCRC", "GotoMin", "Accept", "Reject", "Ping",
        "PS_RDY", "Get_Source_Cap", "Get_Sink_Cap", "DR_Swap", "PR_Swap",
        "VCONN_Swap", "Wait", "Soft_Reset", "Data_Reset",
        "Data_Reset_Complete", "Not_Supported", "Get_Source_Cap_Ext",
        "Get_Status", "FR_Swap", "Get_PPS_Status", "Get_Country_Codes",
        "Get_Sink_Cap_Ext", "Get_Source_Info", "Get_Revision",
    };
    static const char *const data[] = {
        "Reserved", "Source_Capabilities", "Request", "BIST",
        "Sink_Capabilities", "Battery_Status", "Alert", "Get_Country_Info",
        "Enter_USB", "EPR_Request", "EPR_Mode", "Source_Info", "Revision",
        "Reserved", "Reserved", "Vendor_Defined",
    };
    const unsigned type = header & 31u;
    if ((header & 0x8000u) != 0u) {
        return "Extended";
    }
    if ((header & 0x7000u) != 0u) {
        return type < sizeof(data) / sizeof(data[0]) ? data[type] : "Reserved";
    }
    return type < sizeof(control) / sizeof(control[0]) ?
           control[type] : "Reserved";
}
