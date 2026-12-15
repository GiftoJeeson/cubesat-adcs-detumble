#include <math.h>
#include <stdio.h>
#include "adcs_app.h"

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

static bool decode(const uint8_t *buf, size_t len, adcs_frame_t *frame)
{
    adcs_parser_t parser;
    size_t i;

    adcs_parser_init(&parser);
    for (i = 0; i < len; i++) {
        if (adcs_parser_push(&parser, buf[i], frame) == ADCS_PARSE_FRAME) {
            return true;
        }
    }
    return false;
}

static adcs_sample_t sample(uint16_t seq, float bx, float by, float bz, uint32_t rx_ms)
{
    adcs_sample_t s;
    s.b[0] = bx; s.b[1] = by; s.b[2] = bz; s.seq = seq; s.rx_ms = rx_ms;
    return s;
}

static void test_no_sample_no_reply(void)
{
    adcs_app_t app;
    uint8_t out[ADCS_MAX_FRAME];

    adcs_app_init(&app);
    CHECK(adcs_app_step(&app, NULL, 100U, out, sizeof out) == 0U);
}

static void test_matches_bdot_and_seq(void)
{
    adcs_app_t app;
    bdot_t ref;
    bdot_config_t cfg;
    uint8_t out[ADCS_MAX_FRAME];
    adcs_frame_t frame;
    float m[3], mref[3];
    uint8_t status;
    uint16_t overruns, jitter;
    adcs_sample_t s1 = sample(7U, 20e-6f, 10e-6f, 30e-6f, 0U);
    adcs_sample_t s2 = sample(8U, 20.5e-6f, 10e-6f, 29e-6f, 100U);
    size_t n;

    adcs_app_init(&app);
    bdot_default_config(&cfg);
    bdot_init(&ref, &cfg);

    n = adcs_app_step(&app, &s1, 10U, out, sizeof out);
    CHECK(n == ADCS_HEADER_LEN + ADCS_COMMAND_PAYLOAD + ADCS_CRC_LEN);
    CHECK(decode(out, n, &frame));
    CHECK(frame.seq == 7U);
    CHECK(adcs_decode_command(&frame, m, &status, &overruns, &jitter));
    CHECK(status == ADCS_STATUS_FIRST_SAMPLE);
    CHECK(m[0] == 0.0f && m[1] == 0.0f && m[2] == 0.0f);
    (void)bdot_update(&ref, s1.b, 0.01f, mref);

    n = adcs_app_step(&app, &s2, 110U, out, sizeof out);
    CHECK(n > 0U);
    CHECK(decode(out, n, &frame));
    CHECK(frame.seq == 8U);
    CHECK(adcs_decode_command(&frame, m, &status, &overruns, &jitter));
    CHECK(status == ADCS_STATUS_OK);
    (void)bdot_update(&ref, s2.b, 0.01f, mref);
    CHECK(m[0] == mref[0] && m[1] == mref[1] && m[2] == mref[2]);
    CHECK((fabsf(m[0]) <= 0.05f) && (fabsf(m[1]) <= 0.05f) && (fabsf(m[2]) <= 0.05f));
}

static void test_no_new_sample_and_stale(void)
{
    adcs_app_t app;
    uint8_t out[ADCS_MAX_FRAME];
    adcs_frame_t frame;
    float m[3];
    uint8_t status;
    uint16_t overruns, jitter;
    adcs_sample_t s1 = sample(1U, 20e-6f, 10e-6f, 30e-6f, 0U);
    size_t n;

    adcs_app_init(&app);
    CHECK(adcs_app_step(&app, &s1, 5U, out, sizeof out) > 0U);
    /* same sample again, still fresh: nothing to send */
    CHECK(adcs_app_step(&app, &s1, 105U, out, sizeof out) == 0U);
    /* same sample, now older than 500 ms: zero command, bad data, last sequence */
    n = adcs_app_step(&app, &s1, 600U, out, sizeof out);
    CHECK(n > 0U);
    CHECK(decode(out, n, &frame));
    CHECK(frame.seq == 1U);
    CHECK(adcs_decode_command(&frame, m, &status, &overruns, &jitter));
    CHECK(status == ADCS_STATUS_BAD_DATA);
    CHECK(m[0] == 0.0f && m[1] == 0.0f && m[2] == 0.0f);
}

static void test_bad_field_is_bad_data(void)
{
    adcs_app_t app;
    uint8_t out[ADCS_MAX_FRAME];
    adcs_frame_t frame;
    float m[3];
    uint8_t status;
    uint16_t overruns, jitter;
    adcs_sample_t s = sample(3U, 1e-3f, 0.0f, 0.0f, 0U);   /* far too strong */
    size_t n;

    adcs_app_init(&app);
    n = adcs_app_step(&app, &s, 1U, out, sizeof out);
    CHECK(decode(out, n, &frame));
    CHECK(adcs_decode_command(&frame, m, &status, &overruns, &jitter));
    CHECK(status == ADCS_STATUS_BAD_DATA);
}

static void test_timing_counters(void)
{
    adcs_app_t app;
    uint8_t out[ADCS_MAX_FRAME];
    adcs_frame_t frame;
    float m[3];
    uint8_t status;
    uint16_t overruns, jitter;
    adcs_sample_t s = sample(9U, 20e-6f, 10e-6f, 30e-6f, 0U);
    size_t n;

    adcs_app_init(&app);
    adcs_app_record_cycle(&app, 100U, 100U, false);
    CHECK(app.max_jitter_ms == 0U && app.overruns == 0U);
    adcs_app_record_cycle(&app, 200U, 203U, false);
    adcs_app_record_cycle(&app, 300U, 299U, false);
    CHECK(app.max_jitter_ms == 3U);
    adcs_app_record_cycle(&app, 400U, 450U, true);
    CHECK(app.max_jitter_ms == 50U && app.overruns == 1U);
    adcs_app_record_cycle(&app, 0xFFFFFFF0U, 0x00000005U, false);   /* tick wrap: 21 ms */
    CHECK(app.max_jitter_ms == 50U);

    n = adcs_app_step(&app, &s, 1U, out, sizeof out);
    CHECK(decode(out, n, &frame));
    CHECK(adcs_decode_command(&frame, m, &status, &overruns, &jitter));
    CHECK(overruns == 1U && jitter == 50U);
}

int main(void)
{
    test_no_sample_no_reply();
    test_matches_bdot_and_seq();
    test_no_new_sample_and_stale();
    test_bad_field_is_bad_data();
    test_timing_counters();
    printf("%d checks, %d failed\n", tests_run, tests_failed);
    return (tests_failed == 0) ? 0 : 1;
}
