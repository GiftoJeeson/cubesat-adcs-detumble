#include "adcs_link.h"

#include <string.h>

_Static_assert(sizeof(float) == 4U, "the link format assumes 32-bit floats");

static uint16_t crc_update(uint16_t crc, uint8_t byte)
{
    uint16_t value = (uint16_t)(crc ^ (uint16_t)((uint16_t)byte << 8));
    int bit;

    for (bit = 0; bit < 8; bit++) {
        if ((value & 0x8000U) != 0U) {
            value = (uint16_t)((uint16_t)(value << 1) ^ 0x1021U);
        } else {
            value = (uint16_t)(value << 1);

        }
    }
    return value;
}

uint16_t adcs_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    size_t i;

    for (i = 0; i < len; i++) {
        crc = crc_update(crc, data[i]);
    }
    return crc;
}


/* Big-endian (most significant byte first) 32-bit float on the wire */
static void put_f32(uint8_t *dst, float value)
{
    uint32_t bits;

    (void)memcpy(&bits, &value, sizeof bits);
    dst[0] = (uint8_t)(bits >> 24);
    dst[1] = (uint8_t)(bits >> 16);
    dst[2] = (uint8_t)(bits >> 8);
    dst[3] = (uint8_t)bits;
}

static float get_f32(const uint8_t *src)
{
    const uint32_t bits = ((uint32_t)src[0] << 24) | ((uint32_t)src[1] << 16) |
                          ((uint32_t)src[2] << 8) | (uint32_t)src[3];

    float value;

    (void)memcpy(&value, &bits, sizeof value);
    return value;
}

void adcs_parser_init(adcs_parser_t *parser)
{
    (void)memset(parser, 0, sizeof *parser);
    parser->state = ADCS_STATE_SYNC;
}

adcs_parse_result_t adcs_parser_push(adcs_parser_t *parser, uint8_t byte, adcs_frame_t *out)
{
    adcs_parse_result_t result = ADCS_PARSE_NONE;


    switch (parser->state) {
    case ADCS_STATE_SYNC:
        if (byte == ADCS_SYNC) {
            parser->crc = crc_update(0xFFFFU, byte);
            parser->state = ADCS_STATE_TYPE;
        } else {
            parser->ignored_bytes++;
        }
        break;

    case ADCS_STATE_TYPE:
        parser->frame.type = byte;
        parser->crc = crc_update(parser->crc, byte);
        parser->state = ADCS_STATE_SEQ_HI;
        break;


    case ADCS_STATE_SEQ_HI:
        parser->frame.seq = (uint16_t)((uint16_t)byte << 8);
        parser->crc = crc_update(parser->crc, byte);
        parser->state = ADCS_STATE_SEQ_LO;
        break;

    case ADCS_STATE_SEQ_LO:
        parser->frame.seq = (uint16_t)(parser->frame.seq | byte);
        parser->crc = crc_update(parser->crc, byte);
        parser->state = ADCS_STATE_LEN;
        break;

    case ADCS_STATE_LEN:
        if (byte > ADCS_MAX_PAYLOAD) {
            parser->bad_length_count++;
            parser->state = ADCS_STATE_SYNC;

            result = ADCS_PARSE_BAD_LENGTH;
        } else {
            parser->frame.len = byte;
            parser->crc = crc_update(parser->crc, byte);
            parser->index = 0U;
            parser->state = (byte == 0U) ? ADCS_STATE_CRC_HI : ADCS_STATE_PAYLOAD;
        }
        break;

    case ADCS_STATE_PAYLOAD:
        parser->frame.payload[parser->index] = byte;
        parser->index++;
        parser->crc = crc_update(parser->crc, byte);
        if (parser->index >= parser->frame.len) {
            parser->state = ADCS_STATE_CRC_HI;
        }

        break;

    case ADCS_STATE_CRC_HI:
        parser->crc_rx = (uint16_t)((uint16_t)byte << 8);
        parser->state = ADCS_STATE_CRC_LO;
        break;

    case ADCS_STATE_CRC_LO:
        parser->crc_rx = (uint16_t)(parser->crc_rx | byte);
        parser->state = ADCS_STATE_SYNC;
        if (parser->crc_rx == parser->crc) {
            *out = parser->frame;
            result = ADCS_PARSE_FRAME;
        } else {
            parser->bad_crc_count++;
            result = ADCS_PARSE_BAD_CRC;

        }
        break;

    default:
        parser->state = ADCS_STATE_SYNC;
        break;
    }
    return result;
}

size_t adcs_encode_frame(uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t len,
                         uint8_t *out, size_t out_size)
{
    const size_t total = ADCS_HEADER_LEN + (size_t)len + ADCS_CRC_LEN;
    uint16_t crc;


    if ((out == NULL) || ((payload == NULL) && (len > 0U)) || (len > ADCS_MAX_PAYLOAD) ||
        (out_size < total)) {
        return 0U;
    }
    out[0] = (uint8_t)ADCS_SYNC;
    out[1] = type;
    out[2] = (uint8_t)(seq >> 8);
    out[3] = (uint8_t)seq;
    out[4] = len;
    if (len > 0U) {
        (void)memcpy(&out[ADCS_HEADER_LEN], payload, len);
    }
    crc = adcs_crc16(out, ADCS_HEADER_LEN + (size_t)len);
    out[ADCS_HEADER_LEN + len] = (uint8_t)(crc >> 8);
    out[ADCS_HEADER_LEN + len + 1U] = (uint8_t)crc;
    return total;

}

size_t adcs_encode_sensor(uint16_t seq, const float b[3], uint8_t *out, size_t out_size)
{
    uint8_t payload[ADCS_SENSOR_PAYLOAD];
    int i;

    for (i = 0; i < 3; i++) {
        put_f32(&payload[4 * i], b[i]);
    }
    return adcs_encode_frame((uint8_t)ADCS_TYPE_SENSOR, seq, payload, (uint8_t)ADCS_SENSOR_PAYLOAD,
                             out, out_size);
}

bool adcs_decode_sensor(const adcs_frame_t *frame, float b[3])
{

    int i;

    if ((frame->type != ADCS_TYPE_SENSOR) || (frame->len != ADCS_SENSOR_PAYLOAD)) {
        return false;
    }
    for (i = 0; i < 3; i++) {
        b[i] = get_f32(&frame->payload[4 * i]);
    }
    return true;
}

size_t adcs_encode_command(uint16_t seq, const float m[3], uint8_t status, uint16_t overruns,
                           uint16_t max_jitter_ms, uint8_t *out, size_t out_size)
{
    uint8_t payload[ADCS_COMMAND_PAYLOAD];
    int i;


    for (i = 0; i < 3; i++) {
        put_f32(&payload[4 * i], m[i]);
    }
    payload[12] = status;
    payload[13] = (uint8_t)(overruns >> 8);
    payload[14] = (uint8_t)overruns;
    payload[15] = (uint8_t)(max_jitter_ms >> 8);
    payload[16] = (uint8_t)max_jitter_ms;
    return adcs_encode_frame((uint8_t)ADCS_TYPE_COMMAND, seq, payload, (uint8_t)ADCS_COMMAND_PAYLOAD,
                             out, out_size);
}

bool adcs_decode_command(const adcs_frame_t *frame, float m[3], uint8_t *status,
                         uint16_t *overruns, uint16_t *max_jitter_ms)
{

    int i;

    if ((frame->type != ADCS_TYPE_COMMAND) || (frame->len != ADCS_COMMAND_PAYLOAD)) {
        return false;
    }
    for (i = 0; i < 3; i++) {
        m[i] = get_f32(&frame->payload[4 * i]);
    }
    *status = frame->payload[12];
    *overruns = (uint16_t)(((uint16_t)frame->payload[13] << 8) | frame->payload[14]);
    *max_jitter_ms = (uint16_t)(((uint16_t)frame->payload[15] << 8) | frame->payload[16]);
    return true;
}