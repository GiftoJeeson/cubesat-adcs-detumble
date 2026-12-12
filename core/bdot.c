#include "bdot.h"

static float abs_f(float x)
{
    return (x < 0.0f) ? -x : x;
}

void bdot_default_config(bdot_config_t *cfg)
{
    cfg->gain         = 3.0e4f;
    cfg->filter_alpha = 0.3f;
    cfg->period_s     = 0.1f;
    cfg->m_max        = 0.05f;
}

void bdot_reset(bdot_t *ctrl)

{
    int i;

    ctrl->has_prev = false;
    for (i = 0; i < 3; i++) {
        ctrl->prev_b[i] = 0.0f;
        ctrl->bdot_filtered[i] = 0.0f;
    }
}

void bdot_init(bdot_t *ctrl, const bdot_config_t *cfg)
{
    ctrl->cfg = *cfg;
    bdot_reset(ctrl);
}


bdot_status_t bdot_update(bdot_t *ctrl, const float b_meas[3], float age_s, float m_cmd[3])
{
    const float strength_sq = (b_meas[0] * b_meas[0]) + (b_meas[1] * b_meas[1]) + (b_meas[2] * b_meas[2]);
    const bool plausible = (strength_sq >= (BDOT_B_MIN_T * BDOT_B_MIN_T)) &&
                           (strength_sq <= (BDOT_B_MAX_T * BDOT_B_MAX_T));
    const bool fresh = (age_s <= BDOT_MAX_AGE_S);
    float peak = 0.0f;
    int i;

    /* Written so that "not a number" fails the checks (comparisons with NaN are false). */
    if ((!fresh) || (!plausible)) {
        bdot_reset(ctrl);
        for (i = 0; i < 3; i++) {
            m_cmd[i] = 0.0f;
        }
        return BDOT_ZERO_BAD_DATA;

    }

    if (!ctrl->has_prev) {
        for (i = 0; i < 3; i++) {
            ctrl->prev_b[i] = b_meas[i];
            m_cmd[i] = 0.0f;
        }
        ctrl->has_prev = true;
        return BDOT_ZERO_FIRST_SAMPLE;
    }

    for (i = 0; i < 3; i++) {
        const float bdot = (b_meas[i] - ctrl->prev_b[i]) / ctrl->cfg.period_s;
        ctrl->prev_b[i] = b_meas[i];
        ctrl->bdot_filtered[i] = (ctrl->cfg.filter_alpha * bdot) +
                                 ((1.0f - ctrl->cfg.filter_alpha) * ctrl->bdot_filtered[i]);

        m_cmd[i] = -ctrl->cfg.gain * ctrl->bdot_filtered[i];
        if (abs_f(m_cmd[i]) > peak) {
            peak = abs_f(m_cmd[i]);
        }
    }

    if (peak > ctrl->cfg.m_max) {
        const float scale = ctrl->cfg.m_max / peak;
        for (i = 0; i < 3; i++) {
            m_cmd[i] *= scale;
        }
    }
    return BDOT_OK;
}