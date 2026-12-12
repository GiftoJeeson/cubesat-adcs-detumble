#include <stdio.h>
#include "bdot.h"

int main(void)
{
    bdot_t ctrl;
    bdot_config_t cfg;
    float b[3];
    float age_s;
    float m[3];
    bdot_status_t status;

    bdot_default_config(&cfg);
    bdot_init(&ctrl, &cfg);

    while (scanf("%f %f %f %f", &b[0], &b[1], &b[2], &age_s) == 4) {

        status = bdot_update(&ctrl, b, age_s, m);
        printf("%.9g %.9g %.9g %d\n", (double)m[0], (double)m[1], (double)m[2], (int)status);
        fflush(stdout);
    }
    return 0;
}