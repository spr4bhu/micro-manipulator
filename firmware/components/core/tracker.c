#include "tracker.h"

void tracker_init(tracker_t *t, float bandwidth_hz)
{
    float w = 6.2831853f * bandwidth_hz;
    t->kp = 2 * w;                  /* critically damped: no overshoot of its own */
    t->ki = w * w;
    tracker_reset(t, 0);
}

void tracker_reset(tracker_t *t, float pos)
{
    t->pos = pos;
    t->vel = 0;
}

void tracker_update(tracker_t *t, float measured, bool fresh, float dt)
{
    t->pos += t->vel * dt;
    if (fresh) {
        float e = measured - t->pos;
        t->pos += t->kp * dt * e;
        t->vel += t->ki * dt * e;
    }
}

float tracker_now(const tracker_t *t, float age_s)
{
    return t->pos + t->vel * age_s;
}
