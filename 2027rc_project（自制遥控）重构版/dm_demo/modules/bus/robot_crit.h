#ifndef MODULES_BUS_ROBOT_CRIT_H
#define MODULES_BUS_ROBOT_CRIT_H

#include <stdint.h>

#if defined(ROBOT_HOST_TEST)
static inline uint32_t robot_irq_save(void)
{
    return 0u;
}

static inline void robot_irq_restore(uint32_t primask)
{
    (void)primask;
}
#else
#include "stm32h7xx.h"
static inline uint32_t robot_irq_save(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void robot_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}
#endif

/* 抗中断/高优任务并发写入的时间差计算：若 since_ms 比 now_ms 更新（跨 1ms 边沿），返回 0 而非下溢成 0xFFFFFFFF */
static inline uint32_t robot_elapsed_ms(uint32_t now_ms, uint32_t since_ms)
{
    int32_t diff = (int32_t)(now_ms - since_ms);
    return (diff > 0) ? (uint32_t)diff : 0u;
}

#endif /* MODULES_BUS_ROBOT_CRIT_H */
