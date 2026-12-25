#include <stdlib.h>
#include <string.h>
#include "encoders.h"

#define ADDR           0x36
#define REG_CONF_H     0x07
#define REG_CONF_L     0x08
#define REG_STATUS     0x0B
#define REG_RAW_ANGLE  0x0C
#define REG_AGC        0x1A
#define REG_MAGNITUDE  0x1B

/* Slow filter 4x: 0.55 ms delay, 0.030 deg noise of one magnet cycle. Everything else off.
 * Not the factory value (0), so a chip that lost power gives itself away. */
#define CONF_H         0x02
#define CONF_L         0x00
#define CONF_H_MASK    0x3F         /* the top bits are reserved, they are written back unchanged */

#define PLAUSIBLE_DPS  300.0f       /* faster than this needs a second reading to be believed */
#define NOISE_COUNTS   12
#define GAP_MAX        (ENC_CPR / 4)/* could have moved further than this unseen: position lost */
#define RETRY_US       20000        /* the chip needs 10 ms after power-up */
#define RECOVER_LOW_NS 2600
#define READ_STAGE     3
#define SLOW_EVERY     4            /* one slow job every 4 ticks: magnet strength of each encoder every 24 ms */

static int wrap(int d)
{
    return ((d + ENC_CPR / 2) & (ENC_CPR - 1)) - ENC_CPR / 2;
}

static void fault(enc_ch_t *c, enc_fault_t f)
{
    c->faults[f]++;
    c->last_fault = f;
}

static enc_fault_t from_bus(i2c3_err_t e)
{
    return e == I2C3_SDA_LOW ? ENC_FAULT_SDA_LOW : e == I2C3_SCL_LOW ? ENC_FAULT_SCL_LOW : ENC_FAULT_NO_ANSWER;
}

static void go_offline(enc_ch_t *c, int64_t now)
{
    if (c->state == ENC_ONLINE) {
        c->epoch++;
    }
    c->state = ENC_OFFLINE;
    c->have_cand = false;
    c->stage = 0;
    c->t_retry_us = now;
}

/* counts the horn may have moved since the last good reading */
static int reach(const enc_ch_t *c, int64_t now)
{
    float n = PLAUSIBLE_DPS * ENC_COUNTS_PER_DEG * 1e-6f * (float)(now - c->t_good_us) + NOISE_COUNTS;
    return n > ENC_CPR ? ENC_CPR : (int)n;
}

static void accept(enc_ch_t *c, uint16_t raw, int64_t now)
{
    c->abs += wrap(raw - c->raw);
    c->raw = raw;
    c->t_good_us = now;
    c->have_cand = false;
    c->fresh = true;
    c->reads_ok++;
}

static void new_reading(enc_ch_t *c, uint16_t raw, int64_t now)
{
    int d = wrap(raw - c->raw), r = reach(c, now);
    if (abs(d) <= r) {
        accept(c, raw, now);
        return;
    }
    bool mirrored = abs(wrap(raw + c->raw)) <= r;
    /* Too far for one step. Wild readings do not repeat, real movement and a flipped DIR pin do. */
    if (!c->have_cand || abs(wrap(raw - c->cand)) > r) {
        c->have_cand = true;
        c->cand = raw;
        fault(c, mirrored ? ENC_FAULT_MIRROR : ENC_FAULT_JUMP);
        return;
    }
    if (!mirrored && abs(d) < GAP_MAX) {
        accept(c, raw, now);            /* a rotor thrown back by a stop is this fast */
    } else {
        go_offline(c, now);
    }
}

typedef enum { SETTINGS_OK, SETTINGS_WRONG, SETTINGS_FAILED } settings_t;

static settings_t read_settings(encoders_t *e, int i, uint8_t *conf_h)
{
    i2c3_err_t err[I2C3_CH];
    uint8_t rb[I2C3_CH][2], *buf[I2C3_CH] = { rb[0], rb[1], rb[2] };
    if (!i2c3_read(&e->bus, 1u << i, ADDR, REG_CONF_H, buf, 2, err)) {
        fault(&e->ch[i], from_bus(err[i]));
        return SETTINGS_FAILED;
    }
    *conf_h = rb[i][0];
    return (rb[i][0] & CONF_H_MASK) == CONF_H && rb[i][1] == CONF_L ? SETTINGS_OK : SETTINGS_WRONG;
}

static bool write_settings(encoders_t *e, int i, uint8_t old_h)
{
    i2c3_err_t err[I2C3_CH];
    uint8_t h = (uint8_t)((old_h & ~CONF_H_MASK) | CONF_H), l = CONF_L;
    const uint8_t vh[I2C3_CH] = { h, h, h }, vl[I2C3_CH] = { l, l, l };
    if (!i2c3_write(&e->bus, 1u << i, ADDR, REG_CONF_H, vh, err) ||
        !i2c3_write(&e->bus, 1u << i, ADDR, REG_CONF_L, vl, err)) {
        fault(&e->ch[i], from_bus(err[i]));
        return false;
    }
    return true;
}

/* Clock low time that suits the slowest encoder in use. The chip needs 70% of 3.3 V, the ESP32 sees "high"
 * at about half: twice the measured time covers the difference. */
static void set_speed(encoders_t *e)
{
    uint32_t low = 1300;
    for (int i = 0; i < I2C3_CH; i++) {
        const enc_ch_t *c = &e->ch[i];
        if (c->state == ENC_ONLINE && 2 * c->sda_rise_ns + 300 > low) {
            low = 2 * c->sda_rise_ns + 300;
        }
    }
    e->bus.low_ns = low > 5000 ? 5000 : low;
}

static bool read_angle(encoders_t *e, uint32_t mask, uint16_t raw[I2C3_CH], uint32_t *good)
{
    i2c3_err_t err[I2C3_CH];
    uint8_t b[I2C3_CH][2], *buf[I2C3_CH] = { b[0], b[1], b[2] };
    *good = i2c3_read(&e->bus, mask, ADDR, REG_RAW_ANGLE, buf, 2, err);
    for (int i = 0; i < I2C3_CH; i++) {
        uint32_t m = 1u << i;
        if (!(mask & m)) {
            continue;
        }
        if (!(*good & m)) {
            fault(&e->ch[i], from_bus(err[i]));
        } else if (b[i][0] & 0xF0) {
            fault(&e->ch[i], ENC_FAULT_BAD_DATA);
            *good &= ~m;
        } else {
            raw[i] = (uint16_t)(b[i][0] << 8 | b[i][1]);
        }
    }
    return *good != 0;
}

/* One stage per tick, so a recovery never takes long enough to disturb the other encoders. */
static void recover(encoders_t *e, int i, int64_t now)
{
    enc_ch_t *c = &e->ch[i];
    const uint32_t normal_low = e->bus.low_ns;
    uint16_t raw[I2C3_CH];
    uint32_t good;
    uint8_t conf_h;
    int stage = c->stage;
    c->stage = 0;                       /* any failure below starts over */
    c->t_retry_us = now + RETRY_US;
    e->bus.low_ns = RECOVER_LOW_NS;     /* slow, the wires may be bad */
    if (stage == 0) {
        i2c3_err_t err = i2c3_clear(&e->bus, i);
        if (err == I2C3_OK) {
            i2c3_measure_rise(&e->bus, i, &c->sda_rise_ns, &c->scl_rise_ns);
            c->stage = 1;
            c->t_retry_us = now;
        } else {
            fault(c, from_bus(err));
        }
    } else if (stage < READ_STAGE) {    /* 1 = first look, 2 = after writing */
        settings_t s = read_settings(e, i, &conf_h);
        if (s == SETTINGS_OK) {
            c->stage = READ_STAGE;
            c->t_retry_us = stage == 1 ? now : now + RETRY_US;  /* new settings: let the angle settle */
        } else if (s == SETTINGS_WRONG && stage == 1 && write_settings(e, i, conf_h)) {
            c->stage = 2;
            c->t_retry_us = now;
        } else if (s == SETTINGS_WRONG && stage == 2) {
            fault(c, ENC_FAULT_BAD_DATA);       /* written, but did not stick */
        }
    } else if (read_angle(e, 1u << i, raw, &good)) {
        c->raw = raw[i];
        c->abs = raw[i];
        c->t_good_us = now;
        c->state = ENC_ONLINE;
        c->recoveries++;
        set_speed(e);
        return;
    }
    e->bus.low_ns = normal_low;
}

static void slow_job(encoders_t *e, int i, int job, int64_t now)
{
    enc_ch_t *c = &e->ch[i];
    i2c3_err_t err[I2C3_CH];
    uint8_t b[I2C3_CH][2], *buf[I2C3_CH] = { b[0], b[1], b[2] };
    static const struct { uint8_t reg, n; } JOB[] = { { REG_STATUS, 1 }, { REG_AGC, 1 }, { REG_MAGNITUDE, 2 } };
    if (job == 3) {
        uint8_t conf_h;
        if (read_settings(e, i, &conf_h) == SETTINGS_WRONG) {
            fault(c, ENC_FAULT_RESET);  /* it was off for a moment: movement may have been missed */
            go_offline(c, now);
        }
        return;
    }
    if (!i2c3_read(&e->bus, 1u << i, ADDR, JOB[job].reg, buf, JOB[job].n, err)) {
        fault(c, from_bus(err[i]));
        return;
    }
    if (job == 0) {
        c->status = b[i][0];
    } else if (job == 1) {
        c->agc = b[i][0];
    } else {
        c->magnitude = (uint16_t)((b[i][0] & 0x0F) << 8 | b[i][1]);
    }
}

void encoders_init(encoders_t *e, const i2c3_port_t *port)
{
    memset(e, 0, sizeof *e);
    i2c3_init(&e->bus, port);
}

void encoders_tick(encoders_t *e, int64_t now)
{
    uint32_t online = 0, good = 0;
    uint16_t raw[I2C3_CH] = { 0 };
    for (int i = 0; i < I2C3_CH; i++) {
        e->ch[i].fresh = false;
        online |= (uint32_t)(e->ch[i].state == ENC_ONLINE) << i;
    }
    if (online) {
        read_angle(e, online, raw, &good);
    }
    for (int i = 0; i < I2C3_CH; i++) {
        enc_ch_t *c = &e->ch[i];
        if (!(online & (1u << i))) {
            continue;
        }
        if (good & (1u << i)) {
            new_reading(c, raw[i], now);
        }
        if (c->state == ENC_ONLINE && !c->fresh && reach(c, now) >= GAP_MAX) {
            go_offline(c, now);
        }
    }
    /* At most one extra job per tick keeps the run time limited. Recovery goes first, in turn. */
    e->recovering = false;
    uint32_t n = e->n++;
    for (int k = 0; k < I2C3_CH; k++) {
        int i = (int)((n + (uint32_t)k) % I2C3_CH);
        if (e->ch[i].state == ENC_OFFLINE && now >= e->ch[i].t_retry_us) {
            e->recovering = true;
            recover(e, i, now);
            return;
        }
    }
    if (n % SLOW_EVERY == 0) {
        uint32_t s = n / SLOW_EVERY;
        int i = (int)(s % I2C3_CH);
        if (e->ch[i].fresh) {
            static const uint8_t ORDER[] = { 2, 0, 2, 1, 2, 3 };    /* strength every second time */
            slow_job(e, i, ORDER[s / I2C3_CH % 6], now);
        }
    }
}

const char *enc_fault_name(enc_fault_t f)
{
    static const char *const N[ENC_FAULT_NUM] = { "none", "no answer", "SDA stuck low", "SCL stuck low",
        "bad data", "wild reading", "direction flipped (DIR pin)", "chip lost power" };
    return f < ENC_FAULT_NUM ? N[f] : "?";
}
