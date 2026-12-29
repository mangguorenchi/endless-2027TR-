#ifndef TEST_RTOS_H
#define TEST_RTOS_H
#include <stdint.h>
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) (ms)
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t *, uint32_t);
#endif
