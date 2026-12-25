#include <math.h>
#include "board.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "motor.h"

#define TIMER_HZ (PWM_PERIOD * 20000)

static const int PINS[BOARD_AXES][4] = { BOARD_M1_PINS, BOARD_M2_PINS, BOARD_M3_PINS };
static mcpwm_cmpr_handle_t cmp[BOARD_AXES][4];
static float limit;

void motors_power(bool on)
{
    gpio_set_level(BOARD_STBY_GPIO, on);
}

void motors_init(void)
{
    motors_power(false);
    limit = coil_limit(MOTOR_MAX_CURRENT_A, MOTOR_R_COIL_OHM, MOTOR_SUPPLY_V);
    mcpwm_timer_handle_t timer[2];
    for (int g = 0; g < 2; g++) {
        const mcpwm_timer_config_t tc = { .group_id = g, .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
            .resolution_hz = TIMER_HZ, .count_mode = MCPWM_TIMER_COUNT_MODE_UP, .period_ticks = PWM_PERIOD };
        ESP_ERROR_CHECK(mcpwm_new_timer(&tc, &timer[g]));
    }
    for (int coil = 0; coil < BOARD_AXES * 2; coil++) {
        const int g = coil / 3, axis = coil / 2;                /* 3 coils per PWM unit */
        const mcpwm_operator_config_t oc = { .group_id = g };
        mcpwm_oper_handle_t oper;
        ESP_ERROR_CHECK(mcpwm_new_operator(&oc, &oper));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer[g]));
        for (int in = 0; in < 2; in++) {
            const int k = coil % 2 * 2 + in;
            const mcpwm_comparator_config_t cc = { .flags.update_cmp_on_tez = true };
            const mcpwm_generator_config_t gc = { .gen_gpio_num = PINS[axis][k] };
            mcpwm_gen_handle_t gen;
            ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &cc, &cmp[axis][k]));
            ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmp[axis][k], PWM_PERIOD));
            ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gc, &gen));
            /* high from 0 to the compare value; at PWM_PERIOD the compare never comes: always high */
            ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen,
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
            ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen,
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmp[axis][k], MCPWM_GEN_ACTION_LOW)));
        }
    }
    for (int g = 0; g < 2; g++) {
        ESP_ERROR_CHECK(mcpwm_timer_enable(timer[g]));
        ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer[g], MCPWM_TIMER_START_NO_STOP));
    }
}

void motor_set(int axis, float field, float amplitude)
{
    const float a = (amplitude > 1 ? 1 : amplitude > 0 ? amplitude : 0) * limit;
    const coil_high_t h[2] = { coil_high(sinf(field) * a), coil_high(cosf(field) * a) };
    for (int c = 0; c < 2; c++) {
        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmp[axis][2 * c], h[c].in1));
        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmp[axis][2 * c + 1], h[c].in2));
    }
}
