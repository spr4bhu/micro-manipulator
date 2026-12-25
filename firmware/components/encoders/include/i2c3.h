/* I2C master that clocks up to three separate buses at the same moment.
 * The three AS5600 share one address, so each has its own SDA and SCL wire.
 * Clocking them together gives three angles from the same instant.
 *
 * Every wait has a limit, so a broken or shorted wire can never hang the caller.
 * A bus that fails drops out of the transfer; the others carry on.
 * No ESP headers here: the pins come in through i2c3_port_t. */
#ifndef I2C3_H
#define I2C3_H

#include <stdint.h>

#define I2C3_CH    3
#define I2C3_ALL   7u

/* All masks: bit n = channel n. level 1 = released (pulled up), 0 = driven low. */
typedef struct {
    void     (*sda)(uint32_t mask, int level);
    void     (*scl)(uint32_t mask, int level);
    uint32_t (*read_sda)(void);
    uint32_t (*read_scl)(void);
    void     (*wait_ns)(uint32_t ns);
    uint32_t (*now_ns)(void);               /* wraps; only differences are used */
} i2c3_port_t;

typedef enum {
    I2C3_OK = 0,
    I2C3_NO_ANSWER,         /* no acknowledge: unplugged, no power, or locked up */
    I2C3_SDA_LOW,           /* data wire stuck low */
    I2C3_SCL_LOW,           /* clock wire stuck low */
} i2c3_err_t;

typedef struct {
    const i2c3_port_t *port;
    uint32_t low_ns, high_ns;
} i2c3_t;

void i2c3_init(i2c3_t *bus, const i2c3_port_t *port);

/* Both return the mask of channels that succeeded and fill err[] for every channel in mask. */
uint32_t i2c3_read(i2c3_t *bus, uint32_t mask, uint8_t addr, uint8_t reg,
                   uint8_t *buf[I2C3_CH], int n, i2c3_err_t err[I2C3_CH]);
uint32_t i2c3_write(i2c3_t *bus, uint32_t mask, uint8_t addr, uint8_t reg,
                    const uint8_t val[I2C3_CH], i2c3_err_t err[I2C3_CH]);

/* Frees a chip that stopped half way through a byte: 9 clocks, then STOP. */
i2c3_err_t i2c3_clear(i2c3_t *bus, int ch);

/* Time the wires need to go high after release, limited to I2C3_RISE_MAX_NS. */
#define I2C3_RISE_MAX_NS   20000
void i2c3_measure_rise(i2c3_t *bus, int ch, uint32_t *sda_ns, uint32_t *scl_ns);

#endif
