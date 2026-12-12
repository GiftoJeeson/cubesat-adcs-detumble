#ifndef BDOT_H
#define BDOT_H

#include <stdbool.h>

#define BDOT_B_MIN_T      10e-6f   /* smallest plausible field strength, tesla */
#define BDOT_B_MAX_T      80e-6f   /* largest plausible field strength, tesla */
#define BDOT_MAX_AGE_S    0.5f     /* oldest magnetometer data accepted, seconds */

typedef struct {
    float gain;           /* A m^2 per (T/s) */
    float filter_alpha;   /* 1 = no filtering, smaller = more filtering */
    float period_s;       /* time between magnetometer samples, seconds */
    float m_max;          /* largest dipole per axis, A m^2 */
} bdot_config_t;


typedef struct {
    bdot_config_t cfg;
    bool          has_prev;
    float         prev_b[3];
    float         bdot_filtered[3];
} bdot_t;

typedef enum {
    BDOT_OK = 0,
    BDOT_ZERO_FIRST_SAMPLE,   /* no previous sample yet, command is zero */
    BDOT_ZERO_BAD_DATA        /* stale or implausible data, command is zero */
} bdot_status_t;

/* Fills cfg with the default values used in the Python reference. */
void bdot_default_config(bdot_config_t *cfg);


void bdot_init(bdot_t *ctrl, const bdot_config_t *cfg);

/* Forgets the previous sample and the filter state. */
void bdot_reset(bdot_t *ctrl);

/* Computes the dipole command m_cmd (A m^2, body frame) from one magnetometer
 * sample b_meas (tesla, body frame) that is age_s seconds old. */
bdot_status_t bdot_update(bdot_t *ctrl, const float b_meas[3], float age_s, float m_cmd[3]);

#endif