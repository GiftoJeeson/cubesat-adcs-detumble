#ifndef ADCS_APP_H
#define ADCS_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "adcs_link.h"
#include "bdot.h"

#define ADCS_STATUS_OK            0U
#define ADCS_STATUS_FIRST_SAMPLE  1U
#define ADCS_STATUS_BAD_DATA      2U

/* One magnetometer sample as received, with the time (ms) it arrived. */
typedef struct {
    float    b[3];
    uint16_t seq;
    uint32_t rx_ms;
} adcs_sample_t;

typedef struct {
    bdot_t   ctrl;
    bool     have_sample;     /* at least one sample has been used */
    uint16_t last_seq;
    uint32_t last_rx_ms;
    float    last_b[3];

    uint16_t overruns;        /* frames that started after their deadline (saturates) */
    uint16_t max_jitter_ms;   /* largest wake-up error seen (saturates) */
} adcs_app_t;

void adcs_app_init(adcs_app_t *app);

/* Records the timing of one control cycle. expected_ms and actual_ms are the planned
 * and real wake-up times; missed is true when the deadline had already passed. */
void adcs_app_record_cycle(adcs_app_t *app, uint32_t expected_ms, uint32_t actual_ms, bool missed);

/* Runs one control frame. latest is the newest sample received so far, or NULL if none.
 * Writes a command frame to out and returns its length, or 0 when there is nothing to send
 * (no sample has ever arrived, or no new sample arrived and the last one is still fresh).
 * A new sample is answered with its own sequence number. If no new sample has arrived and the
 * last one is older than BDOT_MAX_AGE_S, a zero command with status bad data is sent. */
size_t adcs_app_step(adcs_app_t *app, const adcs_sample_t *latest, uint32_t now_ms,
                     uint8_t *out, size_t out_size);

#endif
