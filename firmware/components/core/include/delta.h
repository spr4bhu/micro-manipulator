/* Where the stage is for three horn angles, and back.
 * Motor 1 pushes along X, 2 along Y, 3 along Z. Stage in mm, 0 0 0 = all horns in the middle. Horns in deg from the
 * middle, right is positive. Plain C. */
#ifndef DELTA_H
#define DELTA_H

#include <stdbool.h>

/* false = no horn angle reaches this place */
bool delta_horns(const float stage[3], float horn[3]);
/* stage: start with a guess, 0 0 0 is good enough. false = the rods cannot meet */
bool delta_stage(const float horn[3], float stage[3]);
/* the rod that leans most against its ball plate, deg */
float delta_tilt(const float stage[3], const float horn[3]);

#endif
