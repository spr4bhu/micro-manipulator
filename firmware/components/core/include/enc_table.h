/* Turns encoder counts into motor degrees with a table measured on the real motor.
 * It removes the wrong scale (magnet pitch) and the ripple (about 0.3 deg, twice per magnet pair).
 *
 * Build: drive the motor slowly one way and back, and add every sample. Friction makes the rotor lag behind
 * the field, one way or the other; the average of both directions cancels it. */
#ifndef ENC_TABLE_H
#define ENC_TABLE_H

#include <stdbool.h>
#include <stdint.h>

#define ENC_TABLE_N      1024       /* over the travel: about 16 points per ripple */

typedef struct {
    int32_t first;                  /* counts at pos[0] */
    float   step;                   /* counts per entry */
    uint16_t n;                     /* entries in use, 0 = no table */
    float   pos[ENC_TABLE_N];       /* motor degrees */
} enc_table_t;

typedef struct {
    int32_t first;
    float   step;
    float   sum[2][ENC_TABLE_N], enc[2][ENC_TABLE_N];
    uint16_t cnt[2][ENC_TABLE_N];
} enc_table_builder_t;

typedef enum {
    TABLE_OK = 0,
    TABLE_GAP,                      /* a stretch without samples in both directions */
    TABLE_SHORT,                    /* too little travel covered */
    TABLE_TURNS_BACK,               /* encoder reverses on the way: horn height or a missing magnet */
    TABLE_LAG,                      /* rotor hangs too far behind: rubbing or weak torque */
} table_result_t;

typedef struct {
    float counts_per_deg;           /* average scale */
    float cycles_per_turn;
    float ripple_deg;               /* half of the highest to lowest correction beyond the scale */
    float lag_deg, lag_max_deg;     /* half the difference between the directions */
    float bad_at_deg;               /* where it failed */
} table_report_t;

/* first..last: counts of the travel, either order */
void enc_table_begin(enc_table_builder_t *b, int32_t first, int32_t last);
/* dir: +1 or -1, direction the field moves. Leave out the first 2 deg after each reversal. */
void enc_table_add(enc_table_builder_t *b, int32_t counts, float field_deg, int dir);
table_result_t enc_table_finish(const enc_table_builder_t *b, float min_travel_deg, enc_table_t *t, table_report_t *r);

/* false = outside the table; the value is then continued in a straight line from the end */
bool enc_table_eval(const enc_table_t *t, int32_t counts, float *deg);
const char *table_result_name(table_result_t r);

#endif
