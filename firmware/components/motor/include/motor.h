/* Three steppers on TB6612 drivers. No current sensing: the voltage limit from board.h is the only current limit. */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include "coil_math.h"

void motors_init(void);             /* outputs at zero, drivers stay off */
void motors_power(bool on);         /* STBY, shared by all three */
/* field: electrical angle in rad; amplitude 0..1 of MOTOR_MAX_CURRENT_A */
void motor_set(int axis, float field, float amplitude);

#endif
