#include <math.h>
#include <stdio.h>
#include "bdot.h"

#define VECTOR_FILE "tests/vectors/bdot_vectors.csv"
#define VECTOR_TOLERANCE 1.0e-6f        /* A m^2, 0.002 % of the full scale */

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

static int is_zero(const float m[3])
{
    return (m[0] == 0.0f) && (m[1] == 0.0f) && (m[2] == 0.0f);
}

static int near_value(float a, float b, float tolerance)
{
    float d = a - b;
    if (d < 0.0f) {
        d = -d;
    }
    return d <= tolerance;
}

static void make_controller(bdot_t *ctrl)
{
    bdot_config_t cfg;
    bdot_default_config(&cfg);
    bdot_init(ctrl, &cfg);
}

static const float B0[3] = { 20e-6f, 10e-6f, -15e-6f };

/* The same checks as tests/test_adcs_components.py */
static void test_first_sample(void)
{
    bdot_t c;
    float m[3];
    make_controller(&c);
    CHECK(bdot_update(&c, B0, 0.0f, m) == BDOT_ZERO_FIRST_SAMPLE);
    CHECK(is_zero(m));
}

static void test_constant_field(void)
{
    bdot_t c;
    float m[3] = { 1.0f, 1.0f, 1.0f };
    int i;
    make_controller(&c);
    for (i = 0; i < 5; i++) {
        (void)bdot_update(&c, B0, 0.0f, m);
    }
    CHECK(near_value(m[0], 0.0f, 1e-9f) && near_value(m[1], 0.0f, 1e-9f) && near_value(m[2], 0.0f, 1e-9f));
}

static void test_command_opposes_the_change(void)
{
    bdot_t c;
    float m[3];
    float b1[3] = { B0[0] + 1e-7f, B0[1], B0[2] };
    make_controller(&c);
    (void)bdot_update(&c, B0, 0.0f, m);
    CHECK(bdot_update(&c, b1, 0.0f, m) == BDOT_OK);
    CHECK(near_value(m[0], -0.009f, 5e-5f));      /* hand calculation: -3e4 * 0.3 * 1e-6 */
    CHECK(near_value(m[1], 0.0f, 5e-5f));
    CHECK(near_value(m[2], 0.0f, 5e-5f));
}

static void test_saturation_keeps_direction(void)
{
    bdot_t c;
    float m[3];
    float b1[3] = { B0[0] + 5e-6f, B0[1] - 3e-6f, B0[2] + 1e-6f };
    make_controller(&c);
    (void)bdot_update(&c, B0, 0.0f, m);
    (void)bdot_update(&c, b1, 0.0f, m);
    CHECK(near_value(fabsf(m[0]), 0.05f, 1e-6f));          /* the largest axis sits on the limit */
    CHECK(fabsf(m[1]) <= 0.05f + 1e-6f && fabsf(m[2]) <= 0.05f + 1e-6f);
    CHECK(near_value(m[1] / m[0], -3.0f / 5.0f, 1e-4f));   /* ratios of the input change */
    CHECK(near_value(m[2] / m[0], 1.0f / 5.0f, 1e-4f));
}

static void test_implausible_field(void)
{
    bdot_t c;
    float m[3];
    const float too_strong[3] = { 1e-3f, 0.0f, 0.0f };
    const float too_weak[3] = { 1e-9f, 0.0f, 0.0f };
    const float not_a_number[3] = { NAN, 0.0f, 0.0f };
    const float infinite[3] = { INFINITY, 0.0f, 0.0f };

    make_controller(&c);
    (void)bdot_update(&c, B0, 0.0f, m);
    CHECK(bdot_update(&c, too_strong, 0.0f, m) == BDOT_ZERO_BAD_DATA && is_zero(m));
    CHECK(bdot_update(&c, too_weak, 0.0f, m) == BDOT_ZERO_BAD_DATA && is_zero(m));
    CHECK(bdot_update(&c, not_a_number, 0.0f, m) == BDOT_ZERO_BAD_DATA && is_zero(m));
    CHECK(bdot_update(&c, infinite, 0.0f, m) == BDOT_ZERO_BAD_DATA && is_zero(m));
}

static void test_stale_data(void)
{
    bdot_t c;
    float m[3];
    make_controller(&c);
    (void)bdot_update(&c, B0, 0.0f, m);
    CHECK(bdot_update(&c, B0, 0.6f, m) == BDOT_ZERO_BAD_DATA && is_zero(m));
    CHECK(bdot_update(&c, B0, NAN, m) == BDOT_ZERO_BAD_DATA && is_zero(m));
}

static void test_restart_after_bad_data(void)
{
    bdot_t c;
    float m[3];
    float b1[3] = { B0[0] + 1e-7f, B0[1], B0[2] };
    make_controller(&c);
    (void)bdot_update(&c, B0, 0.0f, m);
    (void)bdot_update(&c, B0, 1.0f, m);                 /* stale: forget everything */
    CHECK(bdot_update(&c, b1, 0.0f, m) == BDOT_ZERO_FIRST_SAMPLE);
    CHECK(is_zero(m));
}

/* The C code must give the same answers as the Python reference on 500+ recorded samples */
static void test_against_python_vectors(void)
{
    FILE *f = fopen(VECTOR_FILE, "r");
    char line[256];
    bdot_t c;
    int rows = 0;
    int bad_rows = 0;
    float worst = 0.0f;

    CHECK(f != NULL);
    if (f == NULL) {
        return;
    }
    make_controller(&c);
    (void)fgets(line, (int)sizeof line, f);              /* skip the header line */

    while (fgets(line, (int)sizeof line, f) != NULL) {
        float b[3];
        float age;
        float expected[3];
        float m[3];
        int i;

        if (sscanf(line, "%f,%f,%f,%f,%f,%f,%f",
                   &b[0], &b[1], &b[2], &age, &expected[0], &expected[1], &expected[2]) != 7) {
            bad_rows++;
            continue;
        }
        (void)bdot_update(&c, b, age, m);
        for (i = 0; i < 3; i++) {
            const float d = fabsf(m[i] - expected[i]);
            if (d > worst) {
                worst = d;
            }
        }
        rows++;
    }
    (void)fclose(f);

    printf("Vector comparison: %d rows, largest difference %.2e A m^2\n", rows, (double)worst);
    CHECK(bad_rows == 0);
    CHECK(rows >= 500);
    CHECK(worst <= VECTOR_TOLERANCE);
}

int main(void)
{
    test_first_sample();
    test_constant_field();
    test_command_opposes_the_change();
    test_saturation_keeps_direction();
    test_implausible_field();
    test_stale_data();
    test_restart_after_bad_data();
    test_against_python_vectors();

    printf("Tests run: %d, failed: %d\n", tests_run, tests_failed);
    return (tests_failed == 0) ? 0 : 1;
}