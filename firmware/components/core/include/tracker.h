/* Smooth position and speed from the 1 kHz readings. Carries on at the last speed through a missing reading,
 * and can look ahead to make up for the age of the reading. */
#ifndef TRACKER_H
#define TRACKER_H

#include <stdbool.h>

typedef struct {
    float pos, vel;                 /* deg, deg/s */
    float kp, ki;
} tracker_t;

/* bandwidth_hz: higher = faster, noisier speed. 60 is a good start at 1 kHz. */
void  tracker_init(tracker_t *t, float bandwidth_hz);
void  tracker_reset(tracker_t *t, float pos);
void  tracker_update(tracker_t *t, float measured, bool fresh, float dt);
/* where the motor is now, for a reading that is age_s old */
float tracker_now(const tracker_t *t, float age_s);

#endif
