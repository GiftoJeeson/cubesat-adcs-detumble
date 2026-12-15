#ifndef ADCS_LINK_H
#define ADCS_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ADCS_SYNC           0xA6U
#define ADCS_TYPE_SENSOR    0x01U    /* plant to firmware: magnetometer sample */
#define ADCS_TYPE_COMMAND   0x02U    /* firmware to plant: dipole command and diagnostics */
#define ADCS_MAX_PAYLOAD    24U
#define ADCS_HEADER_LEN     5U       /* sync, type, sequence (2), length */
#define ADCS_CRC_LEN        2U
#define ADCS_SENSOR_PAYLOAD 12U      /* three 32-bit floats */
#define ADCS_COMMAND_PAYLOAD 17U     /* three floats, status, overruns (2), max jitter (2) */
#define ADCS_MAX_FRAME      (ADCS_HEADER_LEN + ADCS_MAX_PAYLOAD + ADCS_CRC_LEN)


typedef struct {
    uint8_t  type;
    uint16_t seq;
    uint8_t  len;
    uint8_t  payload[ADCS_MAX_PAYLOAD];
} adcs_frame_t;

typedef enum {
    ADCS_PARSE_NONE = 0,     /* byte accepted, frame not finished yet */
    ADCS_PARSE_FRAME,        /* a complete, valid frame is in out */
    ADCS_PARSE_BAD_CRC,      /* a frame ended but its CRC was wrong, it was dropped */
    ADCS_PARSE_BAD_LENGTH    /* the length field was too large, the frame was dropped */
} adcs_parse_result_t;

typedef enum {

    ADCS_STATE_SYNC = 0,
    ADCS_STATE_TYPE,
    ADCS_STATE_SEQ_HI,
    ADCS_STATE_SEQ_LO,
    ADCS_STATE_LEN,
    ADCS_STATE_PAYLOAD,
    ADCS_STATE_CRC_HI,
    ADCS_STATE_CRC_LO
} adcs_parser_state_t;

typedef struct {
    adcs_parser_state_t state;
    adcs_frame_t        frame;
    uint8_t             index;
    uint16_t            crc;
    uint16_t            crc_rx;

    uint32_t            ignored_bytes;
    uint32_t            bad_crc_count;
    uint32_t            bad_length_count;
} adcs_parser_t;

/* CRC-16/CCITT-FALSE: polynomial 0x1021, start value 0xFFFF */
uint16_t adcs_crc16(const uint8_t *data, size_t len);

void adcs_parser_init(adcs_parser_t *parser);

/* Feeds one received byte to the parser. When the result is ADCS_PARSE_FRAME,
 * the finished frame has been copied to out. */
adcs_parse_result_t adcs_parser_push(adcs_parser_t *parser, uint8_t byte, adcs_frame_t *out);

/* Writes a frame into out. Returns the number of bytes written, or 0 on error. */
size_t adcs_encode_frame(uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t len,

                         uint8_t *out, size_t out_size);

size_t adcs_encode_sensor(uint16_t seq, const float b[3], uint8_t *out, size_t out_size);
bool   adcs_decode_sensor(const adcs_frame_t *frame, float b[3]);

size_t adcs_encode_command(uint16_t seq, const float m[3], uint8_t status, uint16_t overruns,
                           uint16_t max_jitter_ms, uint8_t *out, size_t out_size);
bool   adcs_decode_command(const adcs_frame_t *frame, float m[3], uint8_t *status,
                           uint16_t *overruns, uint16_t *max_jitter_ms);

#endif