#include <math.h>
#include <string.h>
#include "servo.h"

#define ACCEL       200.0f      /* deg/s^2 */
#define SPEED_MAX   60.0f
#define KI          25.0f       /* 1/s: deg of field per deg of error per second */
#define SMOOTH_HZ   40.0f
#define PUSH_RATE   10.0f       /* deg/s, how fast the friction push changes sides */
#define REST_IN     0.002f      /* freeze when closer than this, go on when further than REST_OUT: no hunting */
#define REST_OUT    0.005f
#define LEAD_MAX    1.8f
#define OFF_DEG     1.5f        /* fault when further from where it should be, for OFF_S */
#define OFF_S       0.05f

static float clamp(float v, float lim)
{
    return v > lim ? lim : v < -lim ? -lim : v;
}

void servo_start(servo_t *s, const calib_t *h, int32_t counts, uint32_t epoch)
{
    memset(s, 0, sizeof *s);
    s->table = &h->data.table;
    s->travel = h->data.travel_deg;
    s->lag = h->data.lag_deg;
    s->offset = h->offset;
    s->epoch = epoch;
    s->field = s->goal = s->target = h->p + h->offset;
    enc_table_eval(s->table, counts, &s->pos);
    s->pos_f = s->pos;
    s->state = SERVO_ON;
}

bool servo_move(servo_t *s, float target, float speed)
{
    if (s->state != SERVO_ON || !(target >= SERVO_EDGE_DEG && target <= s->travel - SERVO_EDGE_DEG) || !(speed > 0)) {
        return false;
    }
    s->target = target;
    s->speed = fminf(speed, SPEED_MAX);
    return true;
}

static void fault(servo_t *s, servo_fault_t f)
{
    s->state = SERVO_FAULT;
    s->fault = f;
}

/* one step along the smooth way: limited speed and acceleration, no overshoot */
static void advance(servo_t *s, float dt)
{
    const float left = s->target - s->goal;
    if (fabsf(left) < 1e-5f && fabsf(s->vel) <= ACCEL * dt) {
        s->goal = s->target;
        s->vel = 0;
        return;
    }
    /* fastest speed from which it can still stop in time, allowing for the step length */
    const float a = ACCEL * dt / 2, most = fminf(s->speed, sqrtf(a * a + 2 * ACCEL * fabsf(left)) - a);
    const float want = copysignf(most, left);
    s->vel += clamp(want - s->vel, ACCEL * dt);
    if (fabsf(s->vel * dt) >= fabsf(left) && s->vel * left > 0) {
        s->goal = s->target;
        s->vel = 0;
    } else {
        s->goal += s->vel * dt;
    }
}

void servo_tick(servo_t *s, float dt, bool online, int32_t counts, uint32_t epoch)
{
    if (s->state != SERVO_ON) {
        return;
    }
    if (!online || epoch != s->epoch) {
        fault(s, SF_ENCODER);
        return;
    }
    if (!enc_table_eval(s->table, counts, &s->pos)) {
        fault(s, SF_RANGE);
        return;
    }
    s->pos_f += (s->pos - s->pos_f) * fminf(1, 6.2831853f * SMOOTH_HZ * dt);
    advance(s, dt);

    if (s->vel != 0) {
        s->dir = s->vel > 0 ? 1 : -1;
        s->rest = false;
    }
    s->push += clamp((float)s->dir * s->lag - s->push, PUSH_RATE * dt);

    const float err = s->goal - s->pos_f;
    if (s->vel == 0) {
        s->rest = fabsf(err) < (s->rest ? REST_OUT : REST_IN);
    }
    if (!s->rest) {
        s->corr = clamp(s->corr + KI * dt * err, LEAD_MAX);
    }
    s->field = s->pos + clamp(s->goal + s->push + s->corr - s->pos, LEAD_MAX);

    s->off_s = fabsf(s->goal - s->pos) > OFF_DEG ? s->off_s + dt : 0;
    if (s->off_s > OFF_S) {
        fault(s, SF_FOLLOW);
    }
}
