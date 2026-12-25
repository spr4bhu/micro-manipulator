/* Three AS5600 encoders: read together, checked, and brought back after a fault without a restart.
 *
 * The angle repeats every magnet pair (about 11.6 motor degrees), so the position is only valid while no
 * movement was missed. `epoch` goes up each time that could have happened. Whoever stores a zero stores the
 * epoch with it: a different epoch means the zero is no longer valid. */
#ifndef ENCODERS_H
#define ENCODERS_H

#include <stdbool.h>
#include "i2c3.h"

#define ENC_CPR            4096
#define ENC_COUNTS_PER_DEG 357.5f       /* rough, for limits only; the true scale comes from calibration */

typedef enum {
    ENC_FAULT_NONE = 0,
    ENC_FAULT_NO_ANSWER,
    ENC_FAULT_SDA_LOW,
    ENC_FAULT_SCL_LOW,
    ENC_FAULT_BAD_DATA,     /* bits that are always 0 came back as 1 */
    ENC_FAULT_JUMP,         /* single impossible reading, ignored */
    ENC_FAULT_MIRROR,       /* x became 4096 - x: DIR pin not connected */
    ENC_FAULT_RESET,        /* chip lost power: settings were back to factory */
    ENC_FAULT_NUM
} enc_fault_t;

typedef enum {
    ENC_OFFLINE = 0,        /* being recovered, position not valid */
    ENC_ONLINE,
} enc_state_t;

typedef struct {
    enc_state_t state;
    bool     fresh;                     /* this tick's reading was good */
    uint16_t raw;                       /* 0..4095 */
    int32_t  abs;                       /* counts, unwrapped */
    uint32_t epoch;                     /* see above */
    enc_fault_t last_fault;
    uint32_t faults[ENC_FAULT_NUM];
    uint32_t reads_ok;
    uint32_t recoveries;
    uint8_t  status, agc;               /* status 0x20 = magnet seen */
    uint16_t magnitude;
    uint32_t sda_rise_ns, scl_rise_ns;
    /* internal */
    int      stage;
    int64_t  t_good_us, t_retry_us;
    bool     have_cand;
    uint16_t cand;
} enc_ch_t;

typedef struct {
    i2c3_t   bus;
    enc_ch_t ch[I2C3_CH];
    uint32_t n;
    bool     recovering;                /* this tick did a recovery stage */
} encoders_t;

void encoders_init(encoders_t *e, const i2c3_port_t *port);

/* Call at a fixed rate, 1 kHz. Limited run time whatever the wires do. */
void encoders_tick(encoders_t *e, int64_t now_us);

const char *enc_fault_name(enc_fault_t f);

extern const i2c3_port_t encoders_port_esp;     /* pins from board.h */
void encoders_port_esp_init(void);

#endif
