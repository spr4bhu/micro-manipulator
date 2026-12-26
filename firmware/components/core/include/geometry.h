/* The size of the machine, in mm. Measure your own rods and change TUBE_X, TUBE_Y, TUBE_Z. */
#ifndef GEOMETRY_H
#define GEOMETRY_H

#define TUBE_X           71.0f      /* rods of motor 1, without their balls */
#define TUBE_Y           71.0f      /* rods of motor 2 */
#define TUBE_Z           71.0f      /* rods of motor 3 */
#define BALL_SEAT        0.66f      /* centre of a 2 mm ball, from the end of a tube with a 1.5 mm hole */
#define ROD_LENGTH(tube) ((tube) + 2 * BALL_SEAT)                /* ball centre to ball centre */

#define HORN_ARM         15.0f      /* motor shaft to ball */
#define HORN_TO_STAGE    72.54f     /* with 1 mm balls and the horns in the middle, from the CAD */
#define BALL_RAISE       0.30f      /* a 2 mm ball sits this much higher on its plate than a 1 mm ball */

#define HORN_RIGHT       1          /* 1: turning right pushes the stage away from that motor, -1: pulls */
#define HORN_MAX_DEG     35.0f      /* from the middle; the stops are at 42 */
#define TILT_MAX_DEG     45.0f      /* rod against its ball plate; the tube touches the plate at 53 */

#define BOX_START_MM     0.5f       /* the stage stays within +- this until a script allows more */
#define BOX_MAX_MM       5.0f
#define SPEED_MAX_MM_S   2.0f

#endif
