/* Calibrates one motor: finds both stops, measures the table going left and right, checks it on a second pass at
 * another speed, then measures the travel again and again. Or, with a saved table, finds the left stop and checks.
 * Position p: motor degrees, right is positive. Plain C, tested on the computer. */
#ifndef CALIB_H
#define CALIB_H

#include <stdbool.h>
#include <stdint.h>
#include "enc_table.h"

#define CAL_REPEATS   5
#define CAL_CYCLE_DEG 7.2f               /* one full motor cycle */
#define CAL_VERSION   1

typedef struct {                        /* what is stored on the chip */
    uint32_t version;
    int32_t  left_counts;               /* encoder at the left stop, belongs to table.first */
    float    travel_deg;
    float    phase_deg;                 /* table deg - field deg, 0..7.2: which coil angle belongs to which position */
    float    lag_deg;                   /* friction */
    enc_table_t table;                  /* counts -> deg from the left stop */
} cal_data_t;

typedef enum { CAL_OFF = 0, CAL_RUN, CAL_COMPUTE, CAL_DONE } cal_state_t;
typedef enum {
    CAL_OK = 0, CAL_ENCODER, CAL_LOST_STEPS, CAL_NO_STOP, CAL_TRAVEL, CAL_TABLE, CAL_CHECK, CAL_MOVED, CAL_NO_DATA,
    CAL_STOPPED, CAL_HOST_GONE, CAL_PLACE, CAL_STUCK, CAL_END_NUM
} cal_end_t;

typedef struct { float rms, max; uint32_t n; } cal_error_t;

typedef struct {
    volatile cal_state_t state;
    cal_end_t end;
    volatile bool computed;             /* calib_compute is ready; the tick goes on from there */
    bool   quick;                       /* use the saved table */
    bool   home;                        /* only find the zero and go to the middle, keep the current on */
    bool   here;                        /* only find out where the horn is, keep the current on */
    int    step;                        /* where in the sequence */
    float  p, amp;                      /* outputs: commanded position, current 0..1 */
    /* results */
    cal_data_t data;
    table_result_t table_result;
    table_report_t report;
    cal_error_t check;
    float  left[CAL_REPEATS], right[CAL_REPEATS];   /* where the stops were, deg */
    int    repeats;
    float  shift_deg;                   /* quick: left stop now against the saved one; here: horn slip on the shaft */
    /* internal */
    enc_table_builder_t *b;
    uint32_t epoch;
    float  t, start, moved, target, speed;
    int    dir, op;
    int32_t ref_counts, extreme, left_c, right_c, hist[21];
    float  going_left;                  /* here: horn against field after moving left */
    float  friction_deg;                /* here: how far the horn hangs behind */
    float  ref_p, left_p, right_p, offset;
    int    hist_n;
    bool   first;                       /* first tick of a step */
    double sum2;
} calib_t;

/* saved: NULL = full calibration */
void calib_start(calib_t *c, enc_table_builder_t *b, const cal_data_t *saved, uint32_t epoch);
/* Finds the left stop with a saved table and goes to the middle. Ends with the current still on (amp = 1). */
void calib_start_home(calib_t *c, const cal_data_t *saved, uint32_t epoch);
/* Finds out where the horn is without touching a stop: small movements around where it stands. The encoder repeats
 * every 11.6 deg and the coils every 7.2 deg; only one place within 28 deg of the middle fits
 * both. Ask the user when it is far off: a horn that slipped on its shaft, or stands even further off, can look the same.
 * Ends with the current still on. */
void calib_start_here(calib_t *c, const cal_data_t *saved, uint32_t epoch);
/* whole encoder turns to take off the counts, for the place closest to the middle */
int calib_turns(const cal_data_t *saved, int32_t counts);
void calib_stop(calib_t *c, cal_end_t why);
void calib_tick(calib_t *c, float dt, bool online, int32_t counts, uint32_t epoch, float host_s, bool button);
/* Takes too long for a tick: call from another task while the state is CAL_COMPUTE. */
void calib_compute(calib_t *c);
const char *calib_end_name(cal_end_t e);

#endif
