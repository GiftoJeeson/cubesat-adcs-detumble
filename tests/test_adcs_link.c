#include <stdio.h>
#include <string.h>
#include "adcs_link.h"

#define VECTOR_FILE "tests/vectors/adcs_frames.csv"

static int tests_run = 0;
static int tests_failed = 0;

#define CHECK(condition)                                              \
    do {                                                              \
        tests_run++;                                                  \
        if (!(condition)) {                                           \
            tests_failed++;                                           \
            printf("FAIL at line %d: %s\n", __LINE__, #condition);    \
        }                                                             \
    } while (0)

/* Feeds a whole buffer to the parser and returns how many valid frames came out. */
static int feed(adcs_parser_t *parser, const uint8_t *data, size_t len, adcs_frame_t *last)
{
    int frames = 0;
    size_t i;

    for (i = 0; i < len; i++) {
        if (adcs_parser_push(parser, data[i], last) == ADCS_PARSE_FRAME) {
            frames++;
        }
    }
    return frames;
}

static int hex_to_bytes(const char *hex, uint8_t *out, size_t max)
{
    size_t count = 0;

    while ((hex[0] != '\0') && (hex[1] != '\0') && (count < max)) {
        unsigned int value;
        if (sscanf(hex, "%2x", &value) != 1) {
            return -1;
        }
        out[count] = (uint8_t)value;
        count++;
        hex += 2;
    }
    return (int)count;
}

static void test_crc(void)
{
    const uint8_t text[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };

    CHECK(adcs_crc16(text, sizeof text) == 0x29B1U);
}

/* Same pinned frame as the Python test: sequence 0x0102, field (1.0, -2.0, 0.5) */
static void test_pinned_sensor_frame(void)
{
    const float b[3] = { 1.0f, -2.0f, 0.5f };
    const uint8_t expected_body[17] = { 0xA6, 0x01, 0x01, 0x02, 0x0C, 0x3F, 0x80, 0x00, 0x00,
                                        0xC0, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00 };
    uint8_t frame[ADCS_MAX_FRAME];
    size_t n = adcs_encode_sensor(0x0102U, b, frame, sizeof frame);
    uint16_t crc;

    CHECK(n == 19U);
    CHECK(memcmp(frame, expected_body, sizeof expected_body) == 0);
    crc = adcs_crc16(expected_body, sizeof expected_body);
    CHECK(frame[17] == (uint8_t)(crc >> 8) && frame[18] == (uint8_t)crc);
}

static void test_encoder_refuses_bad_arguments(void)
{
    uint8_t small[10];
    const float b[3] = { 0.0f, 0.0f, 0.0f };
    const uint8_t payload[1] = { 0U };

    CHECK(adcs_encode_sensor(1U, b, small, sizeof small) == 0U);               /* buffer too small */
    CHECK(adcs_encode_frame(1U, 1U, payload, ADCS_MAX_PAYLOAD + 1U, small, sizeof small) == 0U);
    CHECK(adcs_encode_frame(1U, 1U, NULL, 1U, small, sizeof small) == 0U);
}

static void test_sensor_round_trip(void)
{
    const float b[3] = { 2.0e-5f, -1.0e-5f, 1.5e-5f };
    float got[3];
    uint8_t frame[ADCS_MAX_FRAME];
    adcs_parser_t parser;
    adcs_frame_t out;
    size_t n = adcs_encode_sensor(77U, b, frame, sizeof frame);

    adcs_parser_init(&parser);
    CHECK(feed(&parser, frame, n, &out) == 1);
    CHECK(out.type == ADCS_TYPE_SENSOR && out.seq == 77U);
    CHECK(adcs_decode_sensor(&out, got));
    CHECK(got[0] == b[0] && got[1] == b[1] && got[2] == b[2]);
}

static void test_command_round_trip(void)
{
    const float m[3] = { 0.01f, -0.02f, 0.03f };
    float got[3];
    uint8_t status;
    uint16_t overruns;
    uint16_t jitter;
    uint8_t frame[ADCS_MAX_FRAME];
    adcs_parser_t parser;
    adcs_frame_t out;
    size_t n = adcs_encode_command(9U, m, 2U, 513U, 4U, frame, sizeof frame);

    adcs_parser_init(&parser);
    CHECK(feed(&parser, frame, n, &out) == 1);
    CHECK(adcs_decode_command(&out, got, &status, &overruns, &jitter));
    CHECK(got[0] == m[0] && got[1] == m[1] && got[2] == m[2]);
    CHECK(status == 2U && overruns == 513U && jitter == 4U);
}

static void test_decoders_check_type_and_length(void)
{
    adcs_frame_t frame;
    float b[3];
    uint8_t status;
    uint16_t overruns;
    uint16_t jitter;

    (void)memset(&frame, 0, sizeof frame);
    frame.type = ADCS_TYPE_COMMAND;
    frame.len = ADCS_SENSOR_PAYLOAD;
    CHECK(!adcs_decode_sensor(&frame, b));                       /* wrong type */
    frame.type = ADCS_TYPE_SENSOR;
    frame.len = 11U;
    CHECK(!adcs_decode_sensor(&frame, b));                       /* wrong length */
    frame.type = ADCS_TYPE_SENSOR;
    frame.len = ADCS_COMMAND_PAYLOAD;
    CHECK(!adcs_decode_command(&frame, b, &status, &overruns, &jitter));
}

static void test_garbage_and_two_frames(void)
{
    const float b1[3] = { 1.0f, 0.0f, 0.0f };
    const float b2[3] = { 0.0f, 1.0f, 0.0f };
    uint8_t stream[3 + (2 * ADCS_MAX_FRAME)];
    size_t used = 0;
    adcs_parser_t parser;
    adcs_frame_t out;

    stream[0] = 0x00U;
    stream[1] = 0x11U;
    stream[2] = 0x22U;
    used = 3U;
    used += adcs_encode_sensor(1U, b1, &stream[used], sizeof stream - used);
    used += adcs_encode_sensor(2U, b2, &stream[used], sizeof stream - used);

    adcs_parser_init(&parser);
    CHECK(feed(&parser, stream, used, &out) == 2);
    CHECK(out.seq == 2U);
    CHECK(parser.ignored_bytes == 3U);
}

static void test_damaged_frame_is_dropped_and_parser_recovers(void)
{
    const float b[3] = { 1.0f, 2.0f, 3.0f };
    uint8_t stream[2 * ADCS_MAX_FRAME];
    size_t n1;
    size_t n2;
    adcs_parser_t parser;
    adcs_frame_t out;

    n1 = adcs_encode_sensor(1U, b, stream, sizeof stream);
    n2 = adcs_encode_sensor(2U, b, &stream[n1], sizeof stream - n1);
    stream[8] ^= 0x01U;                                   /* flip one bit in the first frame */

    adcs_parser_init(&parser);
    CHECK(feed(&parser, stream, n1 + n2, &out) == 1);
    CHECK(out.seq == 2U);
    CHECK(parser.bad_crc_count == 1U);
}

static void test_impossible_length_is_rejected(void)
{
    const uint8_t bad_header[5] = { 0xA6, 0x01, 0x00, 0x01, 0xFF };
    adcs_parser_t parser;
    adcs_frame_t out;
    size_t i;
    int bad_length_results = 0;

    adcs_parser_init(&parser);
    for (i = 0; i < sizeof bad_header; i++) {
        if (adcs_parser_push(&parser, bad_header[i], &out) == ADCS_PARSE_BAD_LENGTH) {
            bad_length_results++;
        }
    }
    CHECK(bad_length_results == 1);
    CHECK(parser.bad_length_count == 1U);
}

static void test_sync_byte_inside_payload(void)
{
    uint8_t payload[ADCS_SENSOR_PAYLOAD];
    uint8_t frame[ADCS_MAX_FRAME];
    adcs_parser_t parser;
    adcs_frame_t out;
    size_t n;

    (void)memset(payload, 0xA6, sizeof payload);
    n = adcs_encode_frame(ADCS_TYPE_SENSOR, 9U, payload, (uint8_t)sizeof payload, frame, sizeof frame);
    adcs_parser_init(&parser);
    CHECK(feed(&parser, frame, n, &out) == 1);
    CHECK(out.len == ADCS_SENSOR_PAYLOAD && out.payload[0] == 0xA6U && out.payload[11] == 0xA6U);
}

/* Frames written by the Python encoder must decode here, and the C encoder must produce the same bytes */
static void test_against_python_vectors(void)
{
    FILE *f = fopen(VECTOR_FILE, "r");
    char line[256];
    int rows = 0;
    int bad_rows = 0;
    int mismatches = 0;

    CHECK(f != NULL);
    if (f == NULL) {
        return;
    }
    (void)fgets(line, (int)sizeof line, f);               /* skip the header line */

    while (fgets(line, (int)sizeof line, f) != NULL) {
        char kind;
        unsigned int seq;
        unsigned int status;
        unsigned int overruns;
        unsigned int jitter;
        float v[3];
        char hex[128];
        uint8_t python_frame[ADCS_MAX_FRAME];
        uint8_t c_frame[ADCS_MAX_FRAME];
        int python_len;
        size_t c_len;
        adcs_parser_t parser;
        adcs_frame_t out;

        if (sscanf(line, "%c,%u,%f,%f,%f,%u,%u,%u,%127s",
                   &kind, &seq, &v[0], &v[1], &v[2], &status, &overruns, &jitter, hex) != 9) {
            bad_rows++;
            continue;
        }
        python_len = hex_to_bytes(hex, python_frame, sizeof python_frame);
        if (python_len <= 0) {
            bad_rows++;
            continue;
        }

        /* 1. the C parser decodes the Python frame to the expected values */
        adcs_parser_init(&parser);
        if (feed(&parser, python_frame, (size_t)python_len, &out) != 1) {
            mismatches++;
        } else if (kind == 'S') {
            float got[3];
            if (!adcs_decode_sensor(&out, got) || (got[0] != v[0]) || (got[1] != v[1]) || (got[2] != v[2]) ||
                (out.seq != seq)) {
                mismatches++;
            }
        } else {
            float got[3];
            uint8_t got_status;
            uint16_t got_overruns;
            uint16_t got_jitter;
            if (!adcs_decode_command(&out, got, &got_status, &got_overruns, &got_jitter) ||
                (got[0] != v[0]) || (got[1] != v[1]) || (got[2] != v[2]) || (got_status != status) ||
                (got_overruns != overruns) || (got_jitter != jitter) || (out.seq != seq)) {
                mismatches++;
            }
        }

        /* 2. the C encoder gives exactly the same bytes as the Python encoder */
        if (kind == 'S') {
            c_len = adcs_encode_sensor((uint16_t)seq, v, c_frame, sizeof c_frame);
        } else {
            c_len = adcs_encode_command((uint16_t)seq, v, (uint8_t)status, (uint16_t)overruns,
                                        (uint16_t)jitter, c_frame, sizeof c_frame);
        }
        if ((c_len != (size_t)python_len) || (memcmp(c_frame, python_frame, c_len) != 0)) {
            mismatches++;
        }
        rows++;
    }
    (void)fclose(f);

    printf("Vector comparison: %d frames, %d mismatches\n", rows, mismatches);
    CHECK(bad_rows == 0);
    CHECK(rows >= 80);
    CHECK(mismatches == 0);
}

int main(void)
{
    test_crc();
    test_pinned_sensor_frame();
    test_encoder_refuses_bad_arguments();
    test_sensor_round_trip();
    test_command_round_trip();
    test_decoders_check_type_and_length();
    test_garbage_and_two_frames();
    test_damaged_frame_is_dropped_and_parser_recovers();
    test_impossible_length_is_rejected();
    test_sync_byte_inside_payload();
    test_against_python_vectors();

    printf("Tests run: %d, failed: %d\n", tests_run, tests_failed);
    return (tests_failed == 0) ? 0 : 1;
}