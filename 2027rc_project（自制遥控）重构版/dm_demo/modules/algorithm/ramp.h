#ifndef MODULES_ALGO_RAMP_H
#define MODULES_ALGO_RAMP_H

#include <stdint.h>

/* 双向速度斜坡：同向加速走 inc_step，减速或反向换向走 dec_step */
float ramp_axis_step(float target, float current, float inc_step, float dec_step);

/* 整数电流单步限斜率（如夹爪/抬升每 ms 最多变化 GRIP_CURRENT_RAMP_STEP） */
int16_t ramp_i16_step(int16_t target, int16_t current, int16_t max_step);

#endif /* MODULES_ALGO_RAMP_H */
