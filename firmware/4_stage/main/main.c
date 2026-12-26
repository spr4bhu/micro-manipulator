/* The stage in x, y, z. For use with the rods on: never drives to the stops. Motors are off until a command comes.
 *   s                 start: find out where the horns are with small movements, then hold there
 *   g,x,y,z,mm/s      go there in a straight line, mm from the middle
 *   b,mm              allow moves up to +- this far
 *   k                 still here; without it all motors switch off after 1 s     x  off     BOOT button: off
 * Replies: I,phase,encoder mask,missed,late us,tick us every 100 ms (phase 0 off, 1 starting, 2 holding)
 *          A,calibrated mask,horn 1,2,3 every 100 ms while off: deg from the middle, if they are less than 5.8 deg off
 *          Z,horn 1,2,3,slip 1,2,3,friction 1,2,3 once after the start, also when it failed, 0.0001 deg
 *          P,ms,moving,goal x,y,z,measured x,y,z,horn 1,2,3,behind 1,2,3,push 1,2,3,tilt every 10 ms, 0.0001 mm or deg
 *          O,motor,why = everything was switched off      ? = refused */
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "delta.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/usb_serial_jtag.h"
#include "encoders.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "geometry.h"
#include "motor.h"
#include "stage.h"
#include "store.h"

#define TICK_US 1000
#define EVERY   10

typedef struct { char what; float to[3], speed; } cmd_t;
typedef struct { char what; int number; int32_t ms, v[16]; char why[64]; } msg_t;    /* to the computer */

static stage_t stage;
static cal_data_t saved[BOARD_AXES];
static int calibrated;
static QueueHandle_t commands, messages;
static TaskHandle_t control;
static volatile int phase, online_mask;
static volatile int32_t counts_now[BOARD_AXES];
static volatile uint32_t missed, late_us, tick_us;

static bool IRAM_ATTR on_timer(gptimer_handle_t t, const gptimer_alarm_event_data_t *ev, void *arg)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(control, &woken);
    return woken == pdTRUE;
}

static void all_off(int motor, const char *why)
{
    motors_power(false);
    for (int i = 0; i < BOARD_AXES; i++) {
        motor_set(i, 0, 0);
    }
    stage_off(&stage);
    msg_t m = { .what = 'O', .number = motor + 1 };
    strlcpy(m.why, why, sizeof m.why);
    xQueueSend(messages, &m, 0);
}

static void coils(void)
{
    for (int i = 0; i < BOARD_AXES; i++) {
        float p, amp;
        stage_coils(&stage, i, &p, &amp);
        /* right is a falling field angle on these motors */
        motor_set(i, -fmodf(p, CAL_CYCLE_DEG) * MOTOR_POLE_PAIRS * 0.017453293f, amp);
    }
}

static bool run(const cmd_t *c, const stage_encoder_t enc[BOARD_AXES], int online)
{
    switch (c->what) {
    case 'x':
        if (stage.state != STAGE_OFF) {
            all_off(-1, "stopped");
        }
        return true;
    case 's':
        if (stage.state != STAGE_OFF || online != 7 || calibrated != 7) {
            return false;
        }
        missed = late_us = tick_us = 0;
        stage_start(&stage, saved, enc);
        motors_power(true);
        return true;
    case 'b':
        if (stage.state != STAGE_HOLDING || !(c->to[0] > 0 && c->to[0] <= BOX_MAX_MM)) {
            return false;
        }
        stage.box = c->to[0];
        return true;
    case 'g':
        return stage_go(&stage, c->to, c->speed);
    default:
        return true;
    }
}

static int32_t units(float v)
{
    return (int32_t)lroundf(v * 1e4f);
}

static void report_start(const stage_encoder_t enc[BOARD_AXES])
{
    msg_t m = { .what = 'Z' };
    for (int i = 0; i < BOARD_AXES; i++) {
        m.v[i] = units(stage.state == STAGE_HOLDING ? stage_horn(&stage, i) : stage_nearest_horn(&saved[i], enc[i].counts));
        m.v[3 + i] = units(stage.cal[i].shift_deg);
        m.v[6 + i] = units(stage.cal[i].friction_deg);
    }
    xQueueSend(messages, &m, 0);
}

static void report_place(int32_t ms)
{
    msg_t m = { .what = 'P', .ms = ms, .number = stage_moving(&stage) };
    float at[3], horn[3];
    stage_measured(&stage, at);
    for (int i = 0; i < 3; i++) {
        const servo_t *s = &stage.servo[i];
        horn[i] = stage_horn(&stage, i);
        m.v[i] = units(stage.pos[i]);
        m.v[3 + i] = units(at[i]);
        m.v[6 + i] = units(horn[i]);
        m.v[9 + i] = units(s->goal - s->pos);
        m.v[12 + i] = units(s->field - s->pos);
    }
    m.v[15] = units(delta_tilt(at, horn));
    xQueueSend(messages, &m, 0);
}

static void control_task(void *arg)
{
    static encoders_t enc;
    int64_t heard = 0;
    int ticks = 0;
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
        stage_encoder_t e[BOARD_AXES];
        int online = 0;
        for (int i = 0; i < BOARD_AXES; i++) {
            e[i] = (stage_encoder_t){ enc.ch[i].state == ENC_ONLINE, enc.ch[i].abs, enc.ch[i].epoch };
            online |= e[i].online << i;
            counts_now[i] = e[i].counts;
        }
        online_mask = online;

        cmd_t c;
        while (xQueueReceive(commands, &c, 0)) {
            heard = t0;
            if (!run(&c, e, online)) {
                msg_t m = { .what = '?' };
                xQueueSend(messages, &m, 0);
            }
        }
        if (stage.state != STAGE_OFF) {
            if (!gpio_get_level(BOARD_BOOT_GPIO)) {
                all_off(-1, "button");
            } else if (t0 - heard > 1000000) {
                all_off(-1, "computer not heard");
            }
        }
        if (stage.state != STAGE_OFF) {
            const stage_state_t before = stage.state;
            stage_tick(&stage, dt, e);
            if (before == STAGE_STARTING && stage.state != STAGE_STARTING) {
                report_start(e);
                ticks = 0;
            }
            if (stage.state == STAGE_OFF) {
                all_off(stage.fault_motor, stage.fault);
            } else {
                coils();
                if (stage.state == STAGE_HOLDING && ++ticks % EVERY == 0) {
                    report_place((int32_t)(t0 / 1000));
                }
            }
            missed += n - 1;
            late_us = since > late_us ? (uint32_t)since : late_us;
            const uint32_t used = (uint32_t)(esp_timer_get_time() - t0);
            tick_us = used > tick_us ? used : tick_us;
        }
        phase = stage.state;
    }
}

static void say(const char *s)
{
    usb_serial_jtag_write_bytes(s, strlen(s), pdMS_TO_TICKS(100));
}

static void command(const char *line)
{
    cmd_t c = { .what = line[0] };
    bool ok = c.what == 'k' || c.what == 'x' || c.what == 's';
    if (c.what == 'g') {
        ok = sscanf(line, "g,%f,%f,%f,%f", &c.to[0], &c.to[1], &c.to[2], &c.speed) == 4;
    } else if (c.what == 'b') {
        ok = sscanf(line, "b,%f", &c.to[0]) == 1;
    }
    if (!ok) {
        say("?\n");
        return;
    }
    xQueueSend(commands, &c, pdMS_TO_TICKS(10));
}

static void say_message(const msg_t *m)
{
    char out[256];
    int n;
    const int numbers = m->what == 'Z' ? 9 : m->what == 'P' ? 16 : 0;
    if (m->what == 'O') {
        n = snprintf(out, sizeof out, "O,%d,%s", m->number, m->why);
    } else if (m->what == 'P') {
        n = snprintf(out, sizeof out, "P,%" PRId32 ",%d", m->ms, m->number);
    } else {
        n = snprintf(out, sizeof out, "%c", m->what);
    }
    for (int k = 0; k < numbers; k++) {
        n += snprintf(out + n, sizeof out - n, ",%" PRId32, m->v[k]);
    }
    snprintf(out + n, sizeof out - n, "\n");
    say(out);
}

static void say_status(void)
{
    char out[96];
    snprintf(out, sizeof out, "I,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n", phase, online_mask, missed, late_us, tick_us);
    say(out);
    if (phase == STAGE_OFF) {
        int32_t horn[BOARD_AXES];
        for (int i = 0; i < BOARD_AXES; i++) {
            horn[i] = calibrated >> i & 1 ? units(stage_nearest_horn(&saved[i], counts_now[i])) : 0;
        }
        snprintf(out, sizeof out, "A,%d,%" PRId32 ",%" PRId32 ",%" PRId32 "\n", calibrated, horn[0], horn[1], horn[2]);
        say(out);
    }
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
        calibrated |= store_load(i, &saved[i]) << i;
    }
    commands = xQueueCreate(8, sizeof(cmd_t));
    messages = xQueueCreate(32, sizeof(msg_t));
    xTaskCreatePinnedToCore(control_task, "control", 8192, NULL, configMAX_PRIORITIES - 1, NULL, 1);

    char line[64];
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
            say_message(&m);
        }
        if (esp_timer_get_time() > next) {
            next = esp_timer_get_time() + 100000;
            say_status();
        }
    }
}
