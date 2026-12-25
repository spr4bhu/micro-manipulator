/* Closed loop. Motors are off until a command comes.
 *   h,mask              find the zero of the motors in mask (1 + 2 + 4), go to the middle, then hold in closed loop
 *   m,motor,deg,deg/s   go there; positions count from the left stop
 *   k                   still here; without it all motors switch off after 1 s     x  off     BOOT button: off
 * Replies: I,phase,encoder mask,missed,late us,tick us every 100 ms (phase 0 off, 1 finding zero, 2 holding)
 *          E,motor,ms,target,goal,measured,field,rest in 0.0001 deg, every 10 ms for every motor in use
 *          O,motor,why = everything was switched off      ? = refused */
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
#include "servo.h"
#include "store.h"

#define TICK_US 1000
#define EVERY   10

typedef enum { OFF = 0, HOMING, HOLDING } phase_t;
typedef struct { char what; int arg; float to, speed; } cmd_t;
typedef struct { char what; int axis; int32_t ms, v[4]; int rest; char why[32]; } msg_t;     /* to the computer */

static calib_t cal[BOARD_AXES];
static servo_t servo[BOARD_AXES];
static cal_data_t saved[BOARD_AXES];
static QueueHandle_t commands, messages;
static TaskHandle_t control;
static volatile phase_t phase;
static volatile int online_mask;
static volatile uint32_t missed, late_us, tick_us;

static bool IRAM_ATTR on_timer(gptimer_handle_t t, const gptimer_alarm_event_data_t *ev, void *arg)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(control, &woken);
    return woken == pdTRUE;
}

static void all_off(int axis, const char *why)
{
    motors_power(false);
    for (int i = 0; i < BOARD_AXES; i++) {
        motor_set(i, 0, 0);
        servo[i].state = SERVO_OFF;
        cal[i].state = CAL_OFF;
    }
    phase = OFF;
    msg_t m = { .what = 'O', .axis = axis + 1 };
    strlcpy(m.why, why, sizeof m.why);
    xQueueSend(messages, &m, 0);
}

static void coils(int axis, float p, float amp)
{
    /* right is a falling field angle on these motors */
    motor_set(axis, -fmodf(p, CAL_CYCLE_DEG) * MOTOR_POLE_PAIRS * 0.017453293f, amp);
}

static void control_task(void *arg)
{
    static const char *const FAULT[] = { "", "encoder lost", "horn did not follow", "outside the table" };
    static encoders_t enc;
    int64_t heard = 0;
    int mask = 0, ticks = 0;
    float sum[BOARD_AXES] = { 0 };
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
        const uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const float dt = (float)n * TICK_US * 1e-6f;
        uint64_t since = 0;
        gptimer_get_raw_count(timer, &since);
        const int64_t t0 = esp_timer_get_time();
        encoders_tick(&enc, t0);
        int online = 0;
        for (int i = 0; i < BOARD_AXES; i++) {
            online |= (enc.ch[i].state == ENC_ONLINE) << i;
        }
        online_mask = online;

        cmd_t c;
        while (xQueueReceive(commands, &c, 0)) {
            heard = t0;
            bool ok = true;
            if (c.what == 'x' && phase != OFF) {
                all_off(-1, "stopped");
            } else if (c.what == 'h') {
                ok = phase == OFF && (online & c.arg) == c.arg;
                if (ok) {
                    mask = c.arg;
                    missed = late_us = tick_us = 0;
                    for (int i = 0; i < BOARD_AXES; i++) {
                        if (mask >> i & 1) {
                            calib_start_home(&cal[i], &saved[i], enc.ch[i].epoch);
                        }
                    }
                    phase = HOMING;
                    motors_power(true);
                }
            } else if (c.what == 'm') {
                ok = phase == HOLDING && servo_move(&servo[c.arg], c.to, c.speed);
            }
            if (!ok) {
                msg_t m = { .what = '?' };
                xQueueSend(messages, &m, 0);
            }
        }

        if (phase != OFF) {
            if (!gpio_get_level(BOARD_BOOT_GPIO)) {
                all_off(-1, "button");
            } else if (t0 - heard > 1000000) {
                all_off(-1, "computer not heard");
            }
        }
        bool ready = true;
        for (int i = 0; i < BOARD_AXES && phase != OFF; i++) {
            const enc_ch_t *e = &enc.ch[i];
            const bool here = e->state == ENC_ONLINE;
            if (!(mask >> i & 1)) {
                continue;
            }
            if (servo[i].state == SERVO_ON) {
                servo_tick(&servo[i], dt, here, e->abs, e->epoch);
                if (servo[i].state != SERVO_ON) {
                    all_off(i, FAULT[servo[i].fault]);
                    break;
                }
                coils(i, servo_p(&servo[i]), 1);
            } else {
                calib_tick(&cal[i], dt, here, e->abs, e->epoch, 0, false);
                if (cal[i].state == CAL_DONE && cal[i].end != CAL_OK) {
                    all_off(i, calib_end_name(cal[i].end));
                    break;
                }
                coils(i, cal[i].p, cal[i].amp);
                if (cal[i].state == CAL_DONE) {
                    servo_start(&servo[i], &cal[i], e->abs, e->epoch);
                } else {
                    ready = false;
                }
            }
        }
        if (phase == HOMING && ready) {
            phase = HOLDING;
            ticks = 0;
            memset(sum, 0, sizeof sum);
        }
        if (phase == HOLDING) {
            ticks++;
            for (int i = 0; i < BOARD_AXES; i++) {
                const servo_t *s = &servo[i];
                if (!(mask >> i & 1)) {
                    continue;
                }
                sum[i] += s->pos;
                if (ticks % EVERY == 0) {
                    msg_t m = { .what = 'E', .axis = i + 1, .ms = (int32_t)(t0 / 1000), .rest = s->rest,
                                .v = { lroundf(s->target * 1e4f), lroundf(s->goal * 1e4f), lroundf(sum[i] / EVERY * 1e4f), lroundf(s->field * 1e4f) } };
                    xQueueSend(messages, &m, 0);
                    sum[i] = 0;
                }
            }
        }
        if (phase != OFF) {
            missed += n - 1;
            late_us = since > late_us ? (uint32_t)since : late_us;
            uint32_t used = (uint32_t)(esp_timer_get_time() - t0);
            tick_us = used > tick_us ? used : tick_us;
        }
    }
}

static void say(const char *s)
{
    usb_serial_jtag_write_bytes(s, strlen(s), pdMS_TO_TICKS(100));
}

static void command(const char *line)
{
    cmd_t c = { .what = line[0] };
    bool ok = c.what == 'k' || c.what == 'x';
    if (c.what == 'h') {
        ok = sscanf(line, "h,%d", &c.arg) == 1 && c.arg >= 1 && c.arg <= 7;
    } else if (c.what == 'm') {
        ok = sscanf(line, "m,%d,%f,%f", &c.arg, &c.to, &c.speed) == 3 && c.arg >= 1 && c.arg <= BOARD_AXES;
        c.arg--;
    }
    if (!ok) {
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
    store_init();
    for (int i = 0; i < BOARD_AXES; i++) {
        if (!store_load(i, &saved[i])) {
            saved[i].version = 0;                   /* finding zero then ends with "no saved calibration" */
        }
    }
    commands = xQueueCreate(8, sizeof(cmd_t));
    messages = xQueueCreate(64, sizeof(msg_t));
    xTaskCreatePinnedToCore(control_task, "control", 6144, NULL, configMAX_PRIORITIES - 1, NULL, 1);

    char line[48], out[160];
    size_t len = 0;
    int64_t next = 0;
    for (;;) {
        char ch;
        while (usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(2)) == 1) {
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
        msg_t m;
        while (xQueueReceive(messages, &m, 0)) {
            if (m.what == 'E') {
                snprintf(out, sizeof out, "E,%d,%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%d\n", m.axis,
                         m.ms, m.v[0], m.v[1], m.v[2], m.v[3], m.rest);
            } else if (m.what == 'O') {
                snprintf(out, sizeof out, "O,%d,%s\n", m.axis, m.why);
            } else {
                snprintf(out, sizeof out, "?\n");
            }
            say(out);
        }
        if (esp_timer_get_time() > next) {
            next = esp_timer_get_time() + 100000;
            snprintf(out, sizeof out, "I,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n", phase, online_mask, missed, late_us, tick_us);
            say(out);
        }
    }
}
