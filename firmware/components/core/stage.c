#include <math.h>
#include <string.h>
#include "delta.h"
#include "geometry.h"
#include "stage.h"

#define ACCEL       5.0f        /* mm/s^2 */
#define OFF_DEG     0.5f        /* a horn this far from where it should be: everything off */

static void fail(stage_t *s, int motor, const char *why)
{
    stage_off(s);
    s->fault = why;
    s->fault_motor = motor;
}

void stage_off(stage_t *s)
{
    s->state = STAGE_OFF;
    for (int i = 0; i < 3; i++) {
        s->servo[i].state = SERVO_OFF;
        s->cal[i].state = CAL_OFF;
    }
}

void stage_start(stage_t *s, const cal_data_t saved[3], const stage_encoder_t enc[3])
{
    memset(s, 0, sizeof *s);
    s->box = BOX_START_MM;
    for (int i = 0; i < 3; i++) {
        calib_start_here(&s->cal[i], &saved[i], enc[i].epoch);
    }
    s->state = STAGE_STARTING;
}

static float middle(const cal_data_t *d)
{
    return d->travel_deg / 2;
}

float stage_horn(const stage_t *s, int i)
{
    return s->servo[i].pos - middle(&s->cal[i].data);
}

float stage_nearest_horn(const cal_data_t *saved, int32_t counts)
{
    float deg;
    enc_table_eval(&saved->table, counts - 4096 * calib_turns(saved, counts), &deg);
    return deg - middle(saved);
}

bool stage_measured(const stage_t *s, float at[3])
{
    const float horn[3] = { stage_horn(s, 0), stage_horn(s, 1), stage_horn(s, 2) };
    memcpy(at, s->pos, sizeof s->pos);
    return delta_stage(horn, at);
}

bool stage_moving(const stage_t *s)
{
    return s->gone < s->length;
}

static bool reachable(const float at[3])
{
    float horn[3];
    if (!delta_horns(at, horn) || !(delta_tilt(at, horn) <= TILT_MAX_DEG)) {
        return false;
    }
    return fabsf(horn[0]) <= HORN_MAX_DEG && fabsf(horn[1]) <= HORN_MAX_DEG && fabsf(horn[2]) <= HORN_MAX_DEG;
}

bool stage_go(stage_t *s, const float to[3], float speed)
{
    if (s->state != STAGE_HOLDING || stage_moving(s) || !(speed > 0) || !reachable(to)) {
        return false;
    }
    float squares = 0;
    for (int k = 0; k < 3; k++) {
        if (!(fabsf(to[k]) <= s->box + 1e-4f)) {
            return false;
        }
        squares += (to[k] - s->pos[k]) * (to[k] - s->pos[k]);
    }
    memcpy(s->from, s->pos, sizeof s->from);
    memcpy(s->to, to, sizeof s->to);
    s->length = sqrtf(squares);
    s->gone = s->vel = 0;
    s->speed = fminf(speed, SPEED_MAX_MM_S);
    return true;
}

/* All horns were found: from here on the stage moves, not the single motors. */
static void take_over(stage_t *s)
{
    float horn[3];
    for (int i = 0; i < 3; i++) {
        horn[i] = s->servo[i].goal - middle(&s->cal[i].data);
        s->servo[i].off_deg = OFF_DEG;
    }
    if (!delta_stage(horn, s->pos)) {
        fail(s, -1, "horns too far from the middle");
        return;
    }
    s->state = STAGE_HOLDING;
}

static void follow_line(stage_t *s, float dt)
{
    if (!stage_moving(s)) {
        return;
    }
    smooth_step(&s->gone, &s->vel, s->length, s->speed, ACCEL, dt);
    const float part = s->gone / s->length;
    for (int k = 0; k < 3; k++) {
        s->pos[k] = part < 1 ? s->from[k] + part * (s->to[k] - s->from[k]) : s->to[k];
    }
}

void stage_tick(stage_t *s, float dt, const stage_encoder_t enc[3])
{
    static const char *const FAULT[] = { "", "encoder lost", "horn did not follow", "outside the table" };
    if (s->state == STAGE_OFF) {
        return;
    }
    if (s->state == STAGE_HOLDING) {
        float horn[3];
        follow_line(s, dt);
        if (!delta_horns(s->pos, horn)) {
            fail(s, -1, "out of reach");
            return;
        }
        for (int i = 0; i < 3; i++) {
            servo_follow(&s->servo[i], horn[i] + middle(&s->cal[i].data), dt);
        }
    }
    bool ready = true;
    for (int i = 0; i < 3; i++) {
        const stage_encoder_t *e = &enc[i];
        if (s->servo[i].state == SERVO_ON) {
            servo_tick(&s->servo[i], dt, e->online, e->counts, e->epoch);
            if (s->servo[i].state != SERVO_ON) {
                fail(s, i, FAULT[s->servo[i].fault]);
                return;
            }
            continue;
        }
        calib_tick(&s->cal[i], dt, e->online, e->counts, e->epoch, 0, false);
        if (s->cal[i].state != CAL_DONE) {
            ready = false;
        } else if (s->cal[i].end == CAL_OK) {
            servo_start(&s->servo[i], &s->cal[i], e->counts, e->epoch);
        }
    }
    for (int i = 0; i < 3; i++) {
        if (s->cal[i].state == CAL_DONE && s->cal[i].end != CAL_OK) {
            fail(s, i, calib_end_name(s->cal[i].end));
            return;
        }
    }
    if (s->state == STAGE_STARTING && ready) {
        take_over(s);
    }
}

void stage_coils(const stage_t *s, int i, float *p, float *amp)
{
    const bool closed_loop = s->servo[i].state == SERVO_ON;
    *p = closed_loop ? servo_p(&s->servo[i]) : s->cal[i].p;
    *amp = s->state == STAGE_OFF ? 0 : closed_loop ? 1 : s->cal[i].amp;
}
