#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdbool.h>
#include <stdint.h>
#include "remote_config.h"

void bsp_adc_init(void);
bool bsp_adc_read_window(uint16_t out[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT]);

#endif /* BSP_ADC_H */
