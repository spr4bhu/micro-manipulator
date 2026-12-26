#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "calib.h"

#define COUNTS_PER_DEG 355.0f       /* rough, before the table exists; counts fall towards the right */
#define RAMP_S         0.6f
#define HOST_S         1.0f
#define TOUCH_AMP      0.5f         /* less current while looking for a stop: a horn with a weak grip slips on the shaft */
#define AMP_RATE       5.0f         /* 1/s */
#define MARGIN         1.2f         /* stay this far from the stops while measuring */
#define SETTLE_DEG     1.0f         /* after a reversal friction has to turn round first */
#define MAX_OFF_DEG    2.4f         /* horn away from the field; it jumps at 3.6 */
#define CHECK_RMS      0.10f
#define SLIP_MAX       0.6f         /* the next place that fits is 1.3 deg off */
#define FRICTION_MAX   0.8f         /* a horn that does not move at all shows 1.2 */
#define TRAVEL_MIN     75.0f
#define TRAVEL_MAX     92.0f

typedef enum { FIND, GO, BUILD, COMPUTE, CHECK, FINISH } op_t;
typedef enum { REL, FROM_LEFT, FROM_RIGHT } from_t;
typedef enum { NOTHING = 0, SET_LEFT, SET_RIGHT, BEGIN_TABLE, REP_LEFT, REP_RIGHT, USE_SAVED,
               READ_LEFT, READ_RIGHT } then_t;
typedef struct { op_t op; from_t from; float to, speed; then_t then; } step_t;

#define REPEAT  { GO, FROM_LEFT, 4, 20, NOTHING }, { FIND, REL, -8, 5, REP_LEFT }, \
                { GO, FROM_RIGHT, -4, 20, NOTHING }, { FIND, REL, 8, 5, REP_RIGHT }
static const step_t FULL[] = {
    { FIND, REL, -100, 15, NOTHING }, { GO, REL, 4, 10, NOTHING }, { FIND, REL, -8, 5, SET_LEFT },
    { GO, REL, 60, 20, NOTHING }, { FIND, REL, 40, 15, NOTHING }, { GO, REL, -4, 10, NOTHING }, { FIND, REL, 8, 5, SET_RIGHT },
    { GO, FROM_RIGHT, -MARGIN, 10, BEGIN_TABLE },
    { BUILD, FROM_LEFT, MARGIN, 10, NOTHING }, { BUILD, FROM_RIGHT, -MARGIN, 10, NOTHING }, { COMPUTE, REL, 0, 0, NOTHING },
    { CHECK, FROM_LEFT, MARGIN, 15, NOTHING }, { CHECK, FROM_RIGHT, -MARGIN, 15, NOTHING },
    REPEAT, REPEAT, REPEAT, REPEAT, REPEAT,
    { GO, FROM_LEFT, 42, 20, NOTHING }, { FINISH, REL, 0, 0, NOTHING },
};
static const step_t QUICK[] = {
    { FIND, REL, -100, 15, NOTHING }, { GO, REL, 4, 10, NOTHING }, { FIND, REL, -8, 5, USE_SAVED }, { GO, REL, 6, 10, NOTHING },
    { CHECK, FROM_RIGHT, -MARGIN, 15, NOTHING }, { CHECK, FROM_LEFT, MARGIN, 15, NOTHING },
    { GO, FROM_LEFT, 42, 20, NOTHING }, { FINISH, REL, 0, 0, NOTHING },
};

static const step_t HOME[] = {
    { FIND, REL, -100, 20, NOTHING }, { GO, REL, 4, 10, NOTHING }, { FIND, REL, -8, 5, USE_SAVED },
    { GO, FROM_LEFT, 42, 20, NOTHING }, { FINISH, REL, 0, 0, NOTHING },
};

static const step_t HERE[] = {
    { GO, REL, 1.2f, 4, NOTHING }, { GO, REL, -2.4f, 4, READ_LEFT }, { GO, REL, 2.4f, 4, READ_RIGHT },
    { FINISH, REL, 0, 0, NOTHING },
};

static const step_t *now(const calib_t *c)
{
    return (c->here ? HERE : c->home ? HOME : c->quick ? QUICK : FULL) + c->step;
}

static void next(calib_t *c)
{
    const step_t *s = now(c);
    c->start = c->p;
    c->target = s->to + (s->from == FROM_LEFT ? c->left_p : s->from == FROM_RIGHT ? c->right_p : c->p);
    c->dir = c->target < c->p ? -1 : 1;
    c->speed = s->speed;
    c->moved = 0;
    c->hist_n = 0;
    c->first = true;
    if (s->op == COMPUTE) {
        c->state = CAL_COMPUTE;
    }
}

void calib_start(calib_t *c, enc_table_builder_t *b, const cal_data_t *saved, uint32_t epoch)
{
    memset(c, 0, sizeof *c);
    c->b = b;
    c->epoch = epoch;
    c->quick = saved != NULL;
    if (saved) {
        c->data = *saved;
        if (saved->version != CAL_VERSION || saved->table.n < 2 || saved->table.n > ENC_TABLE_N) {
            c->end = CAL_NO_DATA;
            c->state = CAL_DONE;
            return;
        }
    }
    c->t = -1;
    c->state = CAL_RUN;
}

void calib_start_home(calib_t *c, const cal_data_t *saved, uint32_t epoch)
{
    calib_start(c, NULL, saved, epoch);
    c->home = true;
}

void calib_start_here(calib_t *c, const cal_data_t *saved, uint32_t epoch)
{
    calib_start(c, NULL, saved, epoch);
    c->here = true;
}

int calib_turns(const cal_data_t *saved, int32_t counts)
{
    float best = 1e9f;
    int turns = 0;
    const int most = abs(counts - saved->table.first) / 4096 + 9;
    for (int n = -most; n <= most; n++) {
        float deg;
        enc_table_eval(&saved->table, counts - 4096 * n, &deg);
        if (fabsf(deg - saved->travel_deg / 2) < best) {
            best = fabsf(deg - saved->travel_deg / 2);
            turns = n;
        }
    }
    return turns;
}

static void move_table(calib_t *c, int turns)
{
    c->data.table.first += turns * 4096;
    c->data.left_counts += turns * 4096;
}

/* the place closest to the middle that fits the encoder, and the coil angle that belongs to it */
static void guess_place(calib_t *c, int32_t counts)
{
    float deg;
    move_table(c, calib_turns(&c->data, counts));
    enc_table_eval(&c->data.table, counts, &deg);
    c->p = deg - c->data.phase_deg;
}

/* the horn moved both ways, so friction cancels: does this place fit the coils too, or one or two encoder turns further? */
static void find_place(calib_t *c, int32_t counts)
{
    static const int TRY[] = { 0, 1, -1, 2, -2 };
    for (int k = 0; k < 5; k++) {
        float deg;
        enc_table_eval(&c->data.table, counts - 4096 * TRY[k], &deg);
        const float going_right = deg - c->p, offset = going_right + c->friction_deg;
        const float slip = remainderf(offset - c->data.phase_deg, CAL_CYCLE_DEG);
        if (k == 0) {
            c->shift_deg = slip;                /* to report, if nothing fits */
        }
        if (fabsf(slip) < SLIP_MAX) {
            move_table(c, TRY[k]);
            c->offset = offset;
            c->shift_deg = slip;
            return;
        }
    }
    calib_stop(c, CAL_PLACE);
}

void calib_stop(calib_t *c, cal_end_t why)
{
    if (c->state == CAL_RUN || c->state == CAL_COMPUTE) {
        c->end = why;
        c->state = CAL_DONE;
    }
    c->amp = 0;
}

/* horn position from the raw scale, good to about half a degree over the travel */
static float rough(const calib_t *c, int32_t counts)
{
    return c->ref_p - (float)(counts - c->ref_counts) / COUNTS_PER_DEG;
}

static void set_ref(calib_t *c, int32_t counts)
{
    c->ref_counts = counts;
    c->ref_p = c->p;
}

/* the stop was reached; c->extreme is the furthest reading */
static void at_stop(calib_t *c, then_t then)
{
    float deg;
    enc_table_eval(&c->data.table, c->extreme, &deg);
    switch (then) {
    case SET_LEFT:
        c->left_c = c->extreme;
        c->left_p = rough(c, c->extreme);
        break;
    case SET_RIGHT:
        c->right_c = c->extreme;
        c->right_p = rough(c, c->extreme);
        if (c->right_p - c->left_p < TRAVEL_MIN || c->right_p - c->left_p > TRAVEL_MAX) {
            c->data.travel_deg = c->right_p - c->left_p;
            calib_stop(c, CAL_TRAVEL);
        }
        break;
    case REP_LEFT:
        c->left[c->repeats] = deg;
        break;
    case REP_RIGHT:
        c->right[c->repeats++] = deg;
        break;
    case USE_SAVED: {
        /* the encoder repeats every 4096 counts: only the number of whole turns is unknown */
        int32_t d = c->extreme - c->data.left_counts, turns = (int32_t)lroundf((float)d / 4096);
        c->data.table.first += turns * 4096;
        c->data.left_counts += turns * 4096;
        enc_table_eval(&c->data.table, c->extreme, &c->shift_deg);
        /* The coil angle is measured again each time, not taken from the saved phase: the horn may have slipped on the
         * shaft since. ref is the end of the move to the right just before; the horn hangs behind by the friction. */
        float at_ref;
        enc_table_eval(&c->data.table, c->ref_counts, &at_ref);
        c->offset = at_ref - c->ref_p + c->data.lag_deg;
        c->left_p = -c->offset;
        c->right_p = c->data.travel_deg - c->offset;
        if (fabsf(c->shift_deg) > 1) {
            calib_stop(c, CAL_MOVED);
        }
        break;
    }
    default:
        break;
    }
}

static void find(calib_t *c, const step_t *s, int32_t counts)
{
    if ((counts - c->extreme) * c->dir < 0 || c->first) {
        c->extreme = counts;                    /* right = falling counts */
        c->first = false;
    }
    /* one entry per 0.1 deg of field; blocked = less than 0.8 deg of horn for 2 deg of field */
    if (c->moved < SETTLE_DEG + (float)c->hist_n * 0.1f) {
        return;
    }
    int k = c->hist_n++;
    int32_t old = c->hist[(k + 1) % 21];
    c->hist[k % 21] = counts;
    if (k >= 20 && (float)((old - counts) * c->dir) < 0.8f * COUNTS_PER_DEG) {
        at_stop(c, s->then);
        if (c->state == CAL_RUN) {
            c->step++;
            next(c);
        }
    }
}

static void check(calib_t *c, int32_t counts)
{
    float deg;
    enc_table_eval(&c->data.table, counts, &deg);
    /* the horn hangs behind the field by the friction found in the first passes */
    float e = deg - (c->p + c->offset) + (float)c->dir * c->data.lag_deg;
    c->check.n++;
    c->sum2 += (double)e * e;
    c->check.max = fmaxf(c->check.max, fabsf(e));
    c->check.rms = sqrtf((float)(c->sum2 / c->check.n));
}

void calib_tick(calib_t *c, float dt, bool online, int32_t counts, uint32_t epoch, float host_s, bool button)
{
    if (c->state != CAL_RUN && c->state != CAL_COMPUTE) {
        c->amp = 0;
        return;
    }
    if (button || host_s > HOST_S || !online || epoch != c->epoch) {
        calib_stop(c, button ? CAL_STOPPED : host_s > HOST_S ? CAL_HOST_GONE : CAL_ENCODER);
        return;
    }
    if (c->state == CAL_COMPUTE) {
        if (c->computed) {
            if (c->table_result != TABLE_OK) {
                calib_stop(c, CAL_TABLE);
                return;
            }
            c->state = CAL_RUN;
            c->step++;
            next(c);
        }
        return;                                 /* holding still */
    }
    if (c->t < 0 || c->t < 2 * RAMP_S) {        /* current up, then let the horn settle on the field */
        if (c->t < 0 && c->here) {
            guess_place(c, counts);
        }
        c->t = c->t < 0 ? 0 : c->t + dt;
        c->amp = fminf(c->t / RAMP_S, 1);
        if (c->t >= 2 * RAMP_S) {
            set_ref(c, counts);
            next(c);
        }
        return;
    }
    const step_t *s = now(c);
    if (s->op == FINISH && c->home) {
        float deg;
        enc_table_eval(&c->data.table, counts, &deg);
        c->offset = deg - c->p + c->data.lag_deg;   /* again, away from the stop; the last move went right */
        c->end = CAL_OK;
        c->state = CAL_DONE;                    /* the caller takes over with the current on */
        return;
    }
    if (s->op == FINISH && c->here) {
        c->end = CAL_OK;
        c->state = CAL_DONE;
        return;
    }
    if (s->op == FINISH) {
        float rms = c->check.rms;
        calib_stop(c, rms > CHECK_RMS || !(rms >= 0) || c->check.n == 0 ? CAL_CHECK : CAL_OK);
        return;
    }
    const float amp = s->op == FIND ? TOUCH_AMP : 1;
    c->amp += fmaxf(-AMP_RATE * dt, fminf(AMP_RATE * dt, amp - c->amp));
    float d = fminf(c->speed * dt, fabsf(c->target - c->p));
    c->p += (float)c->dir * d;
    c->moved += d;
    if (s->op == FIND) {
        find(c, s, counts);
        if (c->state == CAL_RUN && now(c) == s && fabsf(c->target - c->p) < 1e-4f) {
            calib_stop(c, CAL_NO_STOP);
        }
        return;
    }
    if (c->moved > 1.5f && fabsf(rough(c, counts) - c->p) > MAX_OFF_DEG) {
        calib_stop(c, CAL_LOST_STEPS);
        return;
    }
    if (c->moved > SETTLE_DEG && s->op == BUILD) {
        enc_table_add(c->b, counts, c->p, c->dir);
    } else if (c->moved > SETTLE_DEG && s->op == CHECK) {
        check(c, counts);
    }
    if (fabsf(c->target - c->p) < 1e-4f) {
        set_ref(c, counts);
        if (s->then == BEGIN_TABLE) {
            enc_table_begin(c->b, c->left_c, c->right_c);
        } else if (s->then == READ_LEFT) {
            float deg;
            enc_table_eval(&c->data.table, counts, &deg);
            c->going_left = deg - c->p;
        } else if (s->then == READ_RIGHT) {
            float deg;
            enc_table_eval(&c->data.table, counts, &deg);
            c->friction_deg = (c->going_left - (deg - c->p)) / 2;
            if (fabsf(c->friction_deg) > FRICTION_MAX) {
                calib_stop(c, CAL_STUCK);
            } else {
                find_place(c, counts);
            }
            if (c->state != CAL_RUN) {
                return;
            }
        }
        c->step++;
        next(c);
    }
}

/* Never changes the state itself: the motor may be stopped meanwhile. */
void calib_compute(calib_t *c)
{
    if (c->computed) {
        return;
    }
    enc_table_t *t = &c->data.table;
    c->table_result = enc_table_finish(c->b, 65, t, &c->report);
    if (c->table_result != TABLE_OK) {
        c->computed = true;
        return;
    }
    float zero, right;
    enc_table_eval(t, c->left_c, &zero);
    for (int i = 0; i < t->n; i++) {
        t->pos[i] -= zero;
    }
    enc_table_eval(t, c->right_c, &right);
    c->offset = -zero;
    c->data.version = CAL_VERSION;
    c->data.left_counts = c->left_c;
    c->data.travel_deg = right;
    c->data.lag_deg = c->report.lag_deg;
    c->data.phase_deg = c->offset - CAL_CYCLE_DEG * floorf(c->offset / CAL_CYCLE_DEG);
    c->computed = true;
}

const char *calib_end_name(cal_end_t e)
{
    static const char *const N[CAL_END_NUM] = { "ok", "encoder lost", "horn did not follow the motor", "stop not found",
        "wrong travel", "bad table", "check pass too far off", "left stop moved", "no saved calibration", "stopped",
        "computer not heard", "cannot tell where the horn is: centre it by hand",
        "horn does not move freely" };
    return (unsigned)e < CAL_END_NUM ? N[e] : "?";
}
