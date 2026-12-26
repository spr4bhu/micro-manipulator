/* The three motors as one stage: starts where the horns are, moves in straight lines, and stops everything when
 * something is wrong. Never drives to the stops. Plain C, tested on the computer. */
#ifndef STAGE_H
#define STAGE_H

#include <stdbool.h>
#include <stdint.h>
#include "calib.h"
#include "servo.h"

typedef enum { STAGE_OFF = 0, STAGE_STARTING, STAGE_HOLDING } stage_state_t;
typedef struct { bool online; int32_t counts; uint32_t epoch; } stage_encoder_t;

typedef struct {
    stage_state_t state;
    const char *fault;                  /* why it switched off */
    int     fault_motor;                /* 0..2, -1 = all */
    calib_t cal[3];
    servo_t servo[3];
    float   box;                        /* mm; moves end within +- this */
    float   from[3], to[3], pos[3];     /* mm */
    float   length, gone, vel, speed;   /* of the straight line */
} stage_t;

/* Finds out where each horn is with small movements (1.2 deg), then holds there. */
void stage_start(stage_t *s, const cal_data_t saved[3], const stage_encoder_t enc[3]);
/* Straight line. false = refused: not holding, still moving, outside the box or out of reach */
bool stage_go(stage_t *s, const float to[3], float speed);
bool stage_moving(const stage_t *s);
void stage_tick(stage_t *s, float dt, const stage_encoder_t enc[3]);
void stage_off(stage_t *s);
/* what the coils of motor i get: position in motor deg, current 0..1 */
void stage_coils(const stage_t *s, int i, float *p, float *amp);
/* deg from the middle, measured. While off: the place closest to the middle that fits the encoder. */
float stage_horn(const stage_t *s, int i);
float stage_nearest_horn(const cal_data_t *saved, int32_t counts);
/* where the encoders say the stage is */
bool stage_measured(const stage_t *s, float at[3]);

#endif
