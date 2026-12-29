#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
#include <stddef.h>
#define FDCAN_H
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);
void __set_PRIMASK(uint32_t);
uint32_t HAL_GetTick(void);
void C620_GripperLift_Send(int16_t, int16_t);
#endif
