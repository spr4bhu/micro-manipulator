/* Calibration on the chip. Motors are off until a command comes.
 *   c,mask   full calibration of the motors in mask (1 + 2 + 4), all at the same time; saved if good
 *   h,mask   find the left stop with the saved calibration and check it
 *   k        still here; without it the motors stop after 1 s      x  stop      BOOT button: stop
 * Replies: I,running,encoder mask every 100 ms, with ;state,step,p,counts per motor
 *          R,motor,end,table,bad at,cycles,ripple,lag,lag max,travel,check rms,check max,shift,phase,saved
 *          V,motor,left x5,right x5       T,motor,first,step,values      Z,missed,late us,tick us = finished */
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "calib.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/usb_serial_jtag.h"
#include "encoders.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "motor.h"
#include "store.h"

#define TICK_US 1000

typedef struct { char what; int mask; } cmd_t;

static calib_t cal[BOARD_AXES];
static enc_table_builder_t builder[BOARD_AXES];
static cal_data_t saved[BOARD_AXES];
static bool have[BOARD_AXES];
static QueueHandle_t commands;
static TaskHandle_t control;
static volatile bool running;                   /* control task: true from start until the drivers are off */
static volatile int used_mask, online_mask;
static volatile int32_t counts_now[BOARD_AXES];
static volatile uint32_t missed, late_us, tick_us;

static bool IRAM_ATTR on_timer(gptimer_handle_t t, const gptimer_alarm_event_data_t *ev, void *arg)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(control, &woken);
    return woken == pdTRUE;
}

static void control_task(void *arg)
{
    static encoders_t enc;
    int64_t heard = 0;
    control = xTaskGetCurrentTaskHandle();
    encoders_port_esp_init();
    encoders_init(&enc, &encoders_port_esp);
    gptimer_handle_t timer;
    const gptimer_config_t tc = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP,
                                  .resolution_hz = 1000000 };
    const gptimer_event_callbacks_t cb = { .on_alarm = on_timer };
    const gptimer_alarm_config_t ac = { .alarm_count = TICK_US, .flags.auto_reload_on_alarm = true };
    ESP_ERROR_CHECK(gptimer_new_timer(&tc, &timer));
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cb, NULL));
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &ac));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));

    for (;;) {
        uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint64_t since = 0;
        gptimer_get_raw_count(timer, &since);
        const int64_t t0 = esp_timer_get_time();
        encoders_tick(&enc, t0);
        cmd_t c;
        while (xQueueReceive(commands, &c, 0)) {
            heard = t0;
            if (c.what == 'x') {
                for (int i = 0; i < BOARD_AXES; i++) {
                    calib_stop(&cal[i], CAL_STOPPED);
                }
            } else if (c.what != 'k' && !running) {
                static const cal_data_t none;
                for (int i = 0; i < BOARD_AXES; i++) {
                    cal[i].state = CAL_OFF;
                    if (c.mask >> i & 1) {
                        calib_start(&cal[i], &builder[i], c.what == 'c' ? NULL : have[i] ? &saved[i] : &none, enc.ch[i].epoch);
                    }
                }
                missed = late_us = tick_us = 0;
                used_mask = c.mask;
                running = true;
                motors_power(true);
            }
        }
        const bool button = !gpio_get_level(BOARD_BOOT_GPIO);
        bool on = false;
        int mask = 0;
        for (int i = 0; i < BOARD_AXES; i++) {
            const enc_ch_t *e = &enc.ch[i];
            if (running) {
                calib_tick(&cal[i], n * TICK_US * 1e-6f, e->state == ENC_ONLINE, e->abs, e->epoch,
                           (t0 - heard) * 1e-6f, button);
                /* right is a falling field angle on these motors */
                motor_set(i, -fmodf(cal[i].p, CAL_CYCLE_DEG) * MOTOR_POLE_PAIRS * 0.017453293f, cal[i].amp);
                on |= cal[i].state == CAL_RUN || cal[i].state == CAL_COMPUTE;
            }
            counts_now[i] = e->abs;
            mask |= (e->state == ENC_ONLINE) << i;
        }
        online_mask = mask;
        if (running) {
            missed += n - 1;
            late_us = since > late_us ? (uint32_t)since : late_us;
            uint32_t used = (uint32_t)(esp_timer_get_time() - t0);
            tick_us = used > tick_us ? used : tick_us;
            if (!on) {
                motors_power(false);
                running = false;
            }
        }
    }
}

static void say(const char *s)
{
    usb_serial_jtag_write_bytes(s, strlen(s), pdMS_TO_TICKS(300));
}

static void results(void)
{
    static char out[256];
    for (int i = 0; i < BOARD_AXES; i++) {
        const calib_t *c = &cal[i];
        if (!(used_mask >> i & 1)) {
            continue;
        }
        const bool stored = !c->quick && c->end == CAL_OK && store_save(i, &c->data);       /* motors are off: writing stalls the loop */
        snprintf(out, sizeof out, "R,%d,%d,%d,%.2f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%d\n", i + 1, c->end,
                 c->table_result, c->report.bad_at_deg, c->report.cycles_per_turn, c->report.ripple_deg, c->data.lag_deg,
                 c->report.lag_max_deg, c->data.travel_deg, c->check.rms, c->check.max, c->shift_deg, c->data.phase_deg,
                 stored);
        say(out);
        if (stored) {
            have[i] = store_load(i, &saved[i]);
        }
        snprintf(out, sizeof out, "V,%d", i + 1);
        say(out);
        for (int k = 0; k < 2 * c->repeats; k++) {
            snprintf(out, sizeof out, ",%.4f", k < c->repeats ? c->left[k] : c->right[k - c->repeats]);
            say(out);
        }
        snprintf(out, sizeof out, "\nT,%d,%" PRId32 ",%.6f", i + 1, c->data.table.first, c->data.table.step);
        say(out);
        for (int k = 0; k < c->data.table.n; k++) {
            snprintf(out, sizeof out, ",%.4f", c->data.table.pos[k]);
            say(out);
        }
        say("\n");
    }
    snprintf(out, sizeof out, "Z,%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n", missed, late_us, tick_us);
    say(out);
}

static void command(const char *line)
{
    cmd_t c = { .what = line[0] };
    if (c.what == 'c' || c.what == 'h') {
        char w;
        if (sscanf(line, "%c,%d", &w, &c.mask) != 2 || c.mask < 1 || c.mask > 7) {
            say("?\n");
            return;
        }
    } else if (c.what != 'k' && c.what != 'x') {
        say("?\n");
        return;
    }
    xQueueSend(commands, &c, pdMS_TO_TICKS(10));
}

void app_main(void)
{
    board_init();
    motors_init();
    gpio_reset_pin(BOARD_BOOT_GPIO);
    gpio_set_direction(BOARD_BOOT_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BOARD_BOOT_GPIO, GPIO_PULLUP_ONLY);
    usb_serial_jtag_driver_config_t usb = { .rx_buffer_size = 512, .tx_buffer_size = 4096 };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    if (!store_init()) {
        say("N,storage not readable\n");
    }
    for (int i = 0; i < BOARD_AXES; i++) {
        have[i] = store_load(i, &saved[i]);
    }
    commands = xQueueCreate(8, sizeof(cmd_t));
    xTaskCreatePinnedToCore(control_task, "control", 6144, NULL, configMAX_PRIORITIES - 1, NULL, 1);

    char line[48];
    static char out[256];
    size_t len = 0;
    bool was = false;
    int64_t next = 0;
    for (;;) {
        char ch;
        while (usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(5)) == 1) {
            if (ch == '\n') {
                line[len] = 0;
                if (len) {
                    command(line);
                }
                len = 0;
            } else if (len < sizeof line - 1) {
                line[len++] = ch;
            }
        }
        for (int i = 0; i < BOARD_AXES; i++) {
            if (cal[i].state == CAL_COMPUTE) {
                calib_compute(&cal[i]);
            }
        }
        const bool on = running;
        if (was && !on) {
            results();
        }
        was = on;
        if (esp_timer_get_time() > next) {
            next = esp_timer_get_time() + 100000;
            int n = snprintf(out, sizeof out, "I,%d,%d", on, online_mask);
            for (int i = 0; i < BOARD_AXES; i++) {
                n += snprintf(out + n, sizeof out - n, ";%d,%d,%.3f,%" PRId32, cal[i].state, cal[i].step, cal[i].p, counts_now[i]);
            }
            snprintf(out + n, sizeof out - n, "\n");
            say(out);
        }
    }
}
