#include "encoders.h"
#include "board.h"
#include "driver/gpio.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "soc/gpio_struct.h"

static const int SDA[I2C3_CH] = BOARD_ENC_SDA, SCL[I2C3_CH] = BOARD_ENC_SCL;
static uint64_t sda_bits[8], scl_bits[8];       /* channel mask -> GPIO bits */
static uint32_t cycles_per_us;

static inline void drive(uint64_t bits, int level)
{
    uint32_t lo = (uint32_t)bits, hi = (uint32_t)(bits >> 32);
    if (level) {
        GPIO.out_w1ts = lo;
        GPIO.out1_w1ts.val = hi;
    } else {
        GPIO.out_w1tc = lo;
        GPIO.out1_w1tc.val = hi;
    }
}

static inline uint32_t sample(const int pin[I2C3_CH])
{
    uint64_t in = (uint64_t)GPIO.in1.val << 32 | GPIO.in;
    return (uint32_t)((in >> pin[0]) & 1) | (uint32_t)((in >> pin[1]) & 1) << 1 | (uint32_t)((in >> pin[2]) & 1) << 2;
}

static void sda(uint32_t mask, int level) { drive(sda_bits[mask & 7], level); }
static void scl(uint32_t mask, int level) { drive(scl_bits[mask & 7], level); }
static uint32_t read_sda(void) { return sample(SDA); }
static uint32_t read_scl(void) { return sample(SCL); }

static void wait_ns(uint32_t ns)
{
    uint32_t t0 = esp_cpu_get_cycle_count(), n = ns * cycles_per_us / 1000;
    while (esp_cpu_get_cycle_count() - t0 < n) {
    }
}

/* Counts on from call to call, so it does not jump when the cycle counter wraps. One core only. */
static uint32_t now_ns(void)
{
    static uint32_t last, ns;
    uint32_t c = esp_cpu_get_cycle_count(), us_part = (c - last) * 1000u / cycles_per_us;
    if (c - last > 4000000u) {          /* long pause: the product would overflow, the value is not needed */
        us_part = 0;
    }
    last = c;
    return ns += us_part;
}

const i2c3_port_t encoders_port_esp = { sda, scl, read_sda, read_scl, wait_ns, now_ns };

void encoders_port_esp_init(void)
{
    cycles_per_us = esp_rom_get_cpu_ticks_per_us();
    uint64_t all = 0;
    for (int c = 0; c < I2C3_CH; c++) {
        gpio_reset_pin(SDA[c]);
        gpio_reset_pin(SCL[c]);
        for (int m = 0; m < 8; m++) {
            if (m & (1 << c)) {
                sda_bits[m] |= 1ULL << SDA[c];
                scl_bits[m] |= 1ULL << SCL[c];
            }
        }
        all |= 1ULL << SDA[c] | 1ULL << SCL[c];
    }
    drive(all, 1);
    const gpio_config_t cfg = { .pin_bit_mask = all, .mode = GPIO_MODE_INPUT_OUTPUT_OD,
                                .pull_up_en = GPIO_PULLUP_ENABLE };
    ESP_ERROR_CHECK(gpio_config(&cfg));
}
