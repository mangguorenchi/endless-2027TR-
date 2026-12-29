#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdint.h>

void bsp_gpio_init(void);
void bsp_gpio_pump_set(uint8_t on);
uint8_t bsp_gpio_pump_get(void);
uint8_t bsp_gpio_user_key_pressed(void);

#endif /* BSP_GPIO_H */
