#include <math.h>
#include <string.h>
#include "enc_table.h"

#define MIN_SAMPLES   2
#define MAX_HOLE      2             /* entries in a row that may be filled from their neighbours */
#define LAG_LIMIT     1.2f          /* deg; a stepper lets go at 1.8 */

void enc_table_begin(enc_table_builder_t *b, int32_t first, int32_t last)
{
    memset(b, 0, sizeof *b);
    b->first = first;
    b->step = (float)(last - first) / (ENC_TABLE_N - 1);
}

void enc_table_add(enc_table_builder_t *b, int32_t counts, float field_deg, int dir)
{
    int i = (int)lroundf((float)(counts - b->first) / b->step), d = dir < 0;
    if (i < 0 || i >= ENC_TABLE_N || b->cnt[d][i] == UINT16_MAX) {
        return;
    }
    b->sum[d][i] += field_deg;
    b->enc[d][i] += (float)(counts - b->first) - (float)i * b->step;
    b->cnt[d][i]++;
}

/* Mean field angle in entry i, moved to the exact middle of the entry. */
static float mean(const enc_table_builder_t *b, int d, int i, float deg_per_count)
{
    float n = b->cnt[d][i];
    return b->sum[d][i] / n - b->enc[d][i] / n * deg_per_count;
}

static bool has(const enc_table_builder_t *b, int d, int i)
{
    return b->cnt[d][i] >= MIN_SAMPLES;
}

/* table value between two entries */
static float at(const enc_table_t *t, float x)
{
    int i = (int)floorf(x);
    return t->pos[i] + (x - (float)i) * (t->pos[i + 1] - t->pos[i]);
}

table_result_t enc_table_finish(const enc_table_builder_t *b, float min_travel, enc_table_t *t, table_report_t *r)
{
    memset(r, 0, sizeof *r);
    t->n = 0;
    t->first = b->first;
    t->step = b->step;
    float *pos = t->pos;
    int lo = 0, hi = ENC_TABLE_N - 1;
    while (lo < ENC_TABLE_N && !(has(b, 0, lo) && has(b, 1, lo))) {
        lo++;
    }
    while (hi > lo && !(has(b, 0, hi) && has(b, 1, hi))) {
        hi--;
    }
    const float cycle = 4096 / fabsf(b->step);          /* entries per magnet pair */
    if ((float)(hi - lo) < cycle + 2) {
        return TABLE_SHORT;
    }
    /* rough slope, only to move samples to the middle of their entry */
    const float rough = (mean(b, 0, hi, 0) - mean(b, 0, lo, 0)) / ((float)(hi - lo) * b->step);

    /* 1. where both directions were measured: their average */
    float half_sum = 0, lag_sum = 0;
    int lag_n = 0, hole = 0;
    for (int i = lo; i <= hi; i++) {
        if (!(has(b, 0, i) && has(b, 1, i))) {
            if (++hole > MAX_HOLE) {
                r->bad_at_deg = pos[i - hole];
                return TABLE_GAP;
            }
            continue;
        }
        float up = mean(b, 0, i, rough), down = mean(b, 1, i, rough), half = (up - down) / 2;
        pos[i] = (up + down) / 2;
        half_sum += half;
        lag_sum += fabsf(half);
        lag_n++;
        if (fabsf(half) > r->lag_max_deg) {
            r->lag_max_deg = fabsf(half);
            r->bad_at_deg = pos[i];
        }
        for (; hole; hole--) {                          /* straight line over a small hole */
            int k = i - hole;
            pos[k] = pos[k - 1] + (pos[i] - pos[k - 1]) / (float)(hole + 1);
        }
    }
    r->lag_deg = lag_sum / (float)lag_n;
    if (r->lag_max_deg > LAG_LIMIT) {
        return TABLE_LAG;
    }
    if (fabsf(pos[hi] - pos[lo]) < min_travel) {
        return TABLE_SHORT;
    }

    /* 2. true scale: compare points a whole number of magnet pairs apart, there the ripple cancels */
    const float span = floorf((float)(hi - lo - 1) / cycle) * cycle;
    float diff = 0;
    int n = 0;
    for (int i = lo; (float)i + span < (float)hi; i++, n++) {
        diff += at(t, (float)i + span) - pos[i];
    }
    const float per_entry = diff / (float)n / span, slope = per_entry / b->step;
    r->counts_per_deg = 1 / slope;
    r->cycles_per_turn = fabsf(360 / slope / 4096);
    float low = 0, high = 0;
    for (int i = lo; i <= hi; i++) {
        float off = pos[i] - pos[lo] - per_entry * (float)(i - lo);
        low = fminf(low, off);
        high = fmaxf(high, off);
    }
    r->ripple_deg = (high - low) / 2;

    /* 3. towards the stops: one direction with the known lag, then the ripple of the next magnet pair */
    const float half = half_sum / (float)lag_n;
    while (lo > 0 && (has(b, 0, lo - 1) || has(b, 1, lo - 1))) {
        lo--;
        pos[lo] = has(b, 0, lo) ? mean(b, 0, lo, slope) - half : mean(b, 1, lo, slope) + half;
    }
    while (hi < ENC_TABLE_N - 1 && (has(b, 0, hi + 1) || has(b, 1, hi + 1))) {
        hi++;
        pos[hi] = has(b, 0, hi) ? mean(b, 0, hi, slope) - half : mean(b, 1, hi, slope) + half;
    }
    /* The magnets are not all alike: join the copy to the last measured value, without a step. */
    const float join_lo = pos[lo] - at(t, (float)lo + cycle), join_hi = pos[hi] - at(t, (float)hi - cycle);
    for (int i = lo - 1; i >= 0; i--) {
        pos[i] = at(t, (float)i + cycle) + join_lo;
    }
    for (int i = hi + 1; i < ENC_TABLE_N; i++) {
        pos[i] = at(t, (float)i - cycle) + join_hi;
    }
    for (int i = 4; i < ENC_TABLE_N; i++) {
        if ((pos[i] - pos[i - 4]) * per_entry <= 0) {
            r->bad_at_deg = pos[i];
            return TABLE_TURNS_BACK;
        }
    }
    t->n = ENC_TABLE_N;
    return TABLE_OK;
}

bool enc_table_eval(const enc_table_t *t, int32_t counts, float *deg)
{
    if (t->n < 2) {
        *deg = 0;
        return false;
    }
    float x = (float)(counts - t->first) / t->step;
    int i = (int)floorf(x);
    bool inside = x >= 0 && x <= (float)(t->n - 1);
    if (inside) {
        i = i > t->n - 2 ? t->n - 2 : i;
        *deg = t->pos[i] + (x - (float)i) * (t->pos[i + 1] - t->pos[i]);
    } else {
        float slope = (t->pos[t->n - 1] - t->pos[0]) / (float)(t->n - 1);
        *deg = x < 0 ? t->pos[0] + x * slope : t->pos[t->n - 1] + (x - (float)(t->n - 1)) * slope;
    }
    return inside;
}

const char *table_result_name(table_result_t r)
{
    static const char *const N[] = { "ok", "gap without readings", "too little travel", "encoder turns back",
                                     "motor lags too far behind" };
    return (unsigned)r < sizeof N / sizeof *N ? N[r] : "?";
}
