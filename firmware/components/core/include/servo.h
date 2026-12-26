/* Position control of one motor. The coils hold the horn like a spring; the servo shifts the field until the encoder
 * shows the wanted position. The field never gets more than 1.8 deg (90 deg electrical) away from the horn, so the
 * motor cannot jump a step. Positions: motor deg from the left stop. Plain C, tested on the computer. */
#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>
#include "calib.h"

#define SERVO_EDGE_DEG  4.0f            /* the table is not good enough closer to the stops */

typedef enum { SERVO_OFF = 0, SERVO_ON, SERVO_FAULT } servo_state_t;
typedef enum { SF_NONE = 0, SF_ENCODER, SF_FOLLOW, SF_RANGE } servo_fault_t;

typedef struct {
    servo_state_t state;
    servo_fault_t fault;
    const enc_table_t *table;
    float travel, lag, offset;
    float target, speed;                /* wanted, deg and deg/s */
    float goal, vel;                    /* where it should be now, on the smooth way to the target */
    float pos, pos_f;                   /* measured, and smoothed */
    float push;                         /* friction, on the side of the last movement */
    float corr;                         /* what the encoder adds */
    float field;                        /* output, same scale as the position */
    int   dir;
    bool  rest;                         /* close enough, correction frozen */
    float off_s;                        /* how long too far off */
    float off_deg;                      /* this far off is a fault */
    bool  follow;                       /* the goal comes from servo_follow */
    float turn;                         /* where the goal last changed direction */
    uint32_t epoch;
} servo_t;

/* Takes over from calib_start_home. */
void servo_start(servo_t *s, const calib_t *homed, int32_t counts, uint32_t epoch);
/* false = refused: not on, or too close to a stop */
bool servo_move(servo_t *s, float target, float speed);
/* Instead of servo_move: gives the goal for the next tick, every tick. */
void servo_follow(servo_t *s, float goal, float dt);
/* One step along a smooth way to a target: limited speed and acceleration, no overshoot. */
void smooth_step(float *at, float *vel, float target, float speed, float accel, float dt);
void servo_tick(servo_t *s, float dt, bool online, int32_t counts, uint32_t epoch);
/* what the coils get, in the same scale as calib_t.p */
static inline float servo_p(const servo_t *s) { return s->field - s->offset; }

#endif
