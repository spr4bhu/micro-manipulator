#include "board.h"
#include "driver/gpio.h"

void board_init(void)
{
    gpio_reset_pin(BOARD_STBY_GPIO);
    gpio_set_level(BOARD_STBY_GPIO, 0);
    gpio_set_direction(BOARD_STBY_GPIO, GPIO_MODE_OUTPUT);
}
