#include "i2c3.h"

#define LOW_NS   1300       /* 400 kHz class; raised when the wires rise slowly */
#define HIGH_NS   700

typedef struct {
    i2c3_t *b;
    uint32_t live;          /* channels still taking part */
    i2c3_err_t *err;
} xfer_t;

static void drop(xfer_t *x, uint32_t mask, i2c3_err_t why)
{
    mask &= x->live;
    for (int c = 0; c < I2C3_CH; c++) {
        if (mask & (1u << c)) {
            x->err[c] = why;
        }
    }
    x->live &= ~mask;
    x->b->port->sda(mask, 1);
    x->b->port->scl(mask, 1);
}

/* Releases SCL and waits until it really is high. A stuck channel is dropped, so this can cost
 * I2C3_RISE_MAX_NS only once per channel and transfer. */
static void scl_high(xfer_t *x)
{
    const i2c3_port_t *p = x->b->port;
    p->scl(x->live, 1);
    uint32_t t0 = p->now_ns();
    while ((p->read_scl() & x->live) != x->live) {
        if (p->now_ns() - t0 > I2C3_RISE_MAX_NS) {
            drop(x, x->live & ~p->read_scl(), I2C3_SCL_LOW);
            break;
        }
    }
    p->wait_ns(x->b->high_ns);
}

static void scl_low(xfer_t *x)
{
    x->b->port->scl(x->live, 0);
    x->b->port->wait_ns(150);           /* data hold */
}

static void start(xfer_t *x)            /* also as repeated start */
{
    const i2c3_port_t *p = x->b->port;
    p->sda(x->live, 1);
    p->wait_ns(x->b->low_ns);
    scl_high(x);
    p->sda(x->live, 0);
    p->wait_ns(x->b->high_ns);
    scl_low(x);
}

static void stop(xfer_t *x)
{
    const i2c3_port_t *p = x->b->port;
    p->sda(x->live, 0);
    p->wait_ns(x->b->low_ns);
    scl_high(x);
    p->sda(x->live, 1);
    p->wait_ns(x->b->low_ns);
}

/* data[c] is sent on channel c. A channel without acknowledge gets a STOP of its own and is dropped. */
static void put(xfer_t *x, const uint8_t data[I2C3_CH])
{
    const i2c3_port_t *p = x->b->port;
    for (int bit = 7; bit >= 0; bit--) {
        uint32_t ones = 0;
        for (int c = 0; c < I2C3_CH; c++) {
            ones |= (uint32_t)((data[c] >> bit) & 1) << c;
        }
        p->sda(x->live & ones, 1);
        p->sda(x->live & ~ones, 0);
        p->wait_ns(x->b->low_ns);
        scl_high(x);
        scl_low(x);
    }
    p->sda(x->live, 1);
    p->wait_ns(x->b->low_ns);
    scl_high(x);
    uint32_t nack = p->read_sda() & x->live;
    scl_low(x);
    if (nack) {
        xfer_t end = { x->b, nack, x->err };
        stop(&end);
        drop(x, nack, I2C3_NO_ANSWER);
    }
}

static void put_same(xfer_t *x, uint8_t v)
{
    const uint8_t d[I2C3_CH] = { v, v, v };
    put(x, d);
}

static void get(xfer_t *x, uint8_t *buf[I2C3_CH], int i, int more)
{
    const i2c3_port_t *p = x->b->port;
    uint8_t v[I2C3_CH] = { 0 };
    p->sda(x->live, 1);
    for (int bit = 0; bit < 8; bit++) {
        p->wait_ns(x->b->low_ns);
        scl_high(x);
        uint32_t s = p->read_sda();
        for (int c = 0; c < I2C3_CH; c++) {
            v[c] = (uint8_t)(v[c] << 1 | ((s >> c) & 1));
        }
        scl_low(x);
    }
    p->sda(x->live, !more);
    p->wait_ns(x->b->low_ns);
    scl_high(x);
    scl_low(x);
    for (int c = 0; c < I2C3_CH; c++) {
        if (x->live & (1u << c)) {
            buf[c][i] = v[c];
        }
    }
}

/* Both wires must be high when idle. A wire stuck low would otherwise read as a believable angle of 0. */
static void check_idle(xfer_t *x)
{
    const i2c3_port_t *p = x->b->port;
    drop(x, ~p->read_scl(), I2C3_SCL_LOW);
    drop(x, ~p->read_sda(), I2C3_SDA_LOW);
}

static xfer_t begin(i2c3_t *b, uint32_t mask, i2c3_err_t err[I2C3_CH])
{
    xfer_t x = { b, mask & I2C3_ALL, err };
    for (int c = 0; c < I2C3_CH; c++) {
        if (x.live & (1u << c)) {
            err[c] = I2C3_OK;
        }
    }
    check_idle(&x);
    return x;
}

static uint32_t finish(xfer_t *x)
{
    if (x->live) {
        stop(x);
        check_idle(x);
    }
    return x->live;
}

void i2c3_init(i2c3_t *b, const i2c3_port_t *port)
{
    b->port = port;
    b->low_ns = LOW_NS;
    b->high_ns = HIGH_NS;
    port->sda(I2C3_ALL, 1);
    port->scl(I2C3_ALL, 1);
    port->wait_ns(I2C3_RISE_MAX_NS);
}

uint32_t i2c3_read(i2c3_t *b, uint32_t mask, uint8_t addr, uint8_t reg,
                   uint8_t *buf[I2C3_CH], int n, i2c3_err_t err[I2C3_CH])
{
    xfer_t x = begin(b, mask, err);
    if (x.live) {
        start(&x);
        put_same(&x, (uint8_t)(addr << 1));
        put_same(&x, reg);
    }
    if (x.live) {
        start(&x);
        put_same(&x, (uint8_t)(addr << 1 | 1));
    }
    for (int i = 0; x.live && i < n; i++) {
        get(&x, buf, i, i + 1 < n);
    }
    return finish(&x);
}

uint32_t i2c3_write(i2c3_t *b, uint32_t mask, uint8_t addr, uint8_t reg,
                    const uint8_t val[I2C3_CH], i2c3_err_t err[I2C3_CH])
{
    xfer_t x = begin(b, mask, err);
    if (x.live) {
        start(&x);
        put_same(&x, (uint8_t)(addr << 1));
        put_same(&x, reg);
        put(&x, val);
    }
    return finish(&x);
}

i2c3_err_t i2c3_clear(i2c3_t *b, int ch)
{
    i2c3_err_t err[I2C3_CH] = { I2C3_OK };
    xfer_t x = { b, 1u << ch, err };
    b->port->sda(x.live, 1);
    for (int i = 0; i < 9 && x.live; i++) {
        scl_low(&x);
        b->port->wait_ns(b->low_ns);
        scl_high(&x);
    }
    if (x.live) {
        scl_low(&x);
        stop(&x);
        check_idle(&x);
    }
    return err[ch];
}

static uint32_t rise(const i2c3_port_t *p, void (*line)(uint32_t, int), uint32_t (*get_line)(void), uint32_t m)
{
    line(m, 0);
    p->wait_ns(2000);
    uint32_t t0 = p->now_ns(), t = 0;
    line(m, 1);
    while (!(get_line() & m) && t < I2C3_RISE_MAX_NS) {
        t = p->now_ns() - t0;
    }
    return t;
}

void i2c3_measure_rise(i2c3_t *b, int ch, uint32_t *sda_ns, uint32_t *scl_ns)
{
    const i2c3_port_t *p = b->port;
    uint32_t m = 1u << ch;
    /* SDA is tested while SCL is low, so the chip sees neither START nor STOP */
    p->scl(m, 0);
    p->wait_ns(b->low_ns);
    *sda_ns = rise(p, p->sda, p->read_sda, m);
    *scl_ns = rise(p, p->scl, p->read_scl, m);
    p->wait_ns(b->low_ns);
}
