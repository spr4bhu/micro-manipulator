/* All three encoders at 1 kHz on core 1. Motors stay off.
 * Prints one status line every 20 ms; micromanipulator/scripts/encoders.py shows and judges it.
 *   E,ms,ticks,missed ticks,latest start us,longest normal tick us,longest recovery tick us ; one block per encoder:
 *   state,raw,abs,epoch,reads ok,recoveries,last fault,status,agc,magnitude,sda rise ns,scl rise ns,fault counts... */
#include <inttypes.h>
#include <stdio.h>
#include "board.h"
#include "driver/gptimer.h"
#include "encoders.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TICK_US 1000

typedef struct {
    enc_ch_t ch[I2C3_CH];
    uint32_t ticks, missed, late_us, longest_us, recovery_us;
} status_t;

static status_t shared;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t control;

static bool IRAM_ATTR on_timer(gptimer_handle_t t, const gptimer_alarm_event_data_t *ev, void *arg)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(control, &woken);
    return woken == pdTRUE;
}

static void control_task(void *arg)
{
    static encoders_t enc;
    static status_t s;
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
        gptimer_get_raw_count(timer, &since);       /* us since the timer fired */
        int64_t t0 = esp_timer_get_time();
        encoders_tick(&enc, t0);
        uint32_t used = (uint32_t)(esp_timer_get_time() - t0);
        s.ticks++;
        s.missed += n - 1;
        if (since > s.late_us) {
            s.late_us = (uint32_t)since;
        }
        uint32_t *longest = enc.recovering ? &s.recovery_us : &s.longest_us;
        if (used > *longest) {
            *longest = used;
        }
        for (int i = 0; i < I2C3_CH; i++) {
            s.ch[i] = enc.ch[i];
        }
        portENTER_CRITICAL(&lock);
        shared = s;
        portEXIT_CRITICAL(&lock);
    }
}

void app_main(void)
{
    board_init();
    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);
    static status_t s;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));
        portENTER_CRITICAL(&lock);
        s = shared;
        portEXIT_CRITICAL(&lock);
        printf("E,%" PRId64 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32, esp_timer_get_time() / 1000,
               s.ticks, s.missed, s.late_us, s.longest_us, s.recovery_us);
        for (int i = 0; i < I2C3_CH; i++) {
            const enc_ch_t *c = &s.ch[i];
            printf(";%d,%u,%" PRId32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%d,%u,%u,%u,%" PRIu32 ",%" PRIu32,
                   c->state, c->raw, c->abs, c->epoch, c->reads_ok, c->recoveries, c->last_fault,
                   c->status, c->agc, c->magnitude, c->sda_rise_ns, c->scl_rise_ns);
            for (int f = 1; f < ENC_FAULT_NUM; f++) {
                printf(",%" PRIu32, c->faults[f]);
            }
        }
        printf("\n");
    }
}
