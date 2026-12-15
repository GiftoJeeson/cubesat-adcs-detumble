#include "adcs_app.h"

static uint16_t clamp_u16(uint32_t value)
{
    return (value > 0xFFFFU) ? (uint16_t)0xFFFFU : (uint16_t)value;
}

void adcs_app_init(adcs_app_t *app)
{
    bdot_config_t cfg;
    int i;

    bdot_default_config(&cfg);
    bdot_init(&app->ctrl, &cfg);
    app->have_sample = false;
    app->last_seq = 0U;
    app->last_rx_ms = 0U;
    for (i = 0; i < 3; i++) {
        app->last_b[i] = 0.0f;
    }
    app->overruns = 0U;
    app->max_jitter_ms = 0U;
}

void adcs_app_record_cycle(adcs_app_t *app, uint32_t expected_ms, uint32_t actual_ms, bool missed)
{
    const uint32_t diff = actual_ms - expected_ms;
    /* unsigned wrap-around difference, read as signed so early wake-ups count too */
    const int32_t  signed_diff = (int32_t)diff;
    const uint32_t jitter = (signed_diff < 0) ? (uint32_t)(-signed_diff) : diff;
    const uint16_t jitter16 = clamp_u16(jitter);

    if (jitter16 > app->max_jitter_ms) {
        app->max_jitter_ms = jitter16;
    }
    if (missed && (app->overruns < 0xFFFFU)) {
        app->overruns++;
    }
}

size_t adcs_app_step(adcs_app_t *app, const adcs_sample_t *latest, uint32_t now_ms,
                     uint8_t *out, size_t out_size)
{
    float m[3] = {0.0f, 0.0f, 0.0f};
    uint8_t status;
    uint16_t seq;
    float age_s;
    int i;

    if ((latest == NULL) && (!app->have_sample)) {
        return 0U;
    }

    if ((latest != NULL) && ((!app->have_sample) || (latest->seq != app->last_seq))) {
        bdot_status_t result;

        app->have_sample = true;
        app->last_seq = latest->seq;
        app->last_rx_ms = latest->rx_ms;
        for (i = 0; i < 3; i++) {
            app->last_b[i] = latest->b[i];
        }
        age_s = (float)(now_ms - latest->rx_ms) / 1000.0f;
        result = bdot_update(&app->ctrl, app->last_b, age_s, m);
        status = (result == BDOT_OK) ? ADCS_STATUS_OK
               : (result == BDOT_ZERO_FIRST_SAMPLE) ? ADCS_STATUS_FIRST_SAMPLE
               : ADCS_STATUS_BAD_DATA;
        seq = app->last_seq;
    } else {
        /* no new sample this frame */
        age_s = (float)(now_ms - app->last_rx_ms) / 1000.0f;
        if (age_s <= BDOT_MAX_AGE_S) {
            return 0U;
        }
        bdot_reset(&app->ctrl);
        status = ADCS_STATUS_BAD_DATA;
        seq = app->last_seq;
    }

    return adcs_encode_command(seq, m, status, app->overruns, app->max_jitter_ms, out, out_size);
}
