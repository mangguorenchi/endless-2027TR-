#include "bsp_gpio.h"
#include "gpio.h"

static volatile uint8_t s_pump_state = 0u;

void bsp_gpio_init(void)
{
    Board_UserKeyInit();
    bsp_gpio_pump_set(0u);
}

void bsp_gpio_pump_set(uint8_t on)
{
    uint8_t level = (on != 0u) ? 1u : 0u;
    s_pump_state = level;
    Board_PumpSet(level);
}

uint8_t bsp_gpio_pump_get(void)
{
    return s_pump_state;
}

uint8_t bsp_gpio_user_key_pressed(void)
{
    return Board_UserKeyPressed();
}
