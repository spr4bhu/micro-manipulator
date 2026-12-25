/* Coil voltage -> how long each driver input is high in one PWM period. Plain C, tested on the computer.
 *
 * TB6612, PWMA/PWMB tied high:  IN 1,0 = drive +   0,1 = drive -   1,1 = brake (coil shorted)   0,0 = coil off
 * Drive, then brake: the current keeps flowing between pulses, so its average follows the duty. */
#ifndef COIL_MATH_H
#define COIL_MATH_H

#include <stdint.h>

#define PWM_PERIOD 4000             /* ticks of 12.5 ns: 20 kHz, 4000 levels */

typedef struct { uint16_t in1, in2; } coil_high_t;      /* ticks high, 1..PWM_PERIOD (1 tick is too short to matter) */

/* v: -1..1 of the supply voltage */
coil_high_t coil_high(float v);

/* supply fraction that gives the allowed peak current, at most 1 */
float coil_limit(float max_current_a, float r_ohm, float supply_v);

#endif
