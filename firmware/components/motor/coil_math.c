#include <math.h>
#include "coil_math.h"

coil_high_t coil_high(float v)
{
    float a = fabsf(v);
    a = a <= 1 ? a : a > 1 ? 1 : 0;         /* NaN -> 0 */
    int on = (int)lroundf(a * PWM_PERIOD);
    int full = PWM_PERIOD;                  /* the input of the drive direction */
    int part = PWM_PERIOD - on;             /* the other one */
    part = part < 1 ? 1 : part;
    return v >= 0 ? (coil_high_t){ (uint16_t)full, (uint16_t)part } : (coil_high_t){ (uint16_t)part, (uint16_t)full };
}

float coil_limit(float max_current_a, float r_ohm, float supply_v)
{
    float d = max_current_a * r_ohm / supply_v;
    return d > 1 ? 1 : d;
}
