#ifndef BSP_WDT_H
#define BSP_WDT_H

#include <stdint.h>

typedef enum
{
    BSP_WDT_TASK_CHASSIS      = 0,
    BSP_WDT_TASK_GRIPPER_LIFT = 1,
    BSP_WDT_TASK_ROBOT_CMD    = 2,
    BSP_WDT_TASK_SUCTION      = 3,
    BSP_WDT_TASK_COUNT        = 4
} bsp_wdt_task_t;

/* Keil Watch 可观测：哪个关键任务停滞（非 0 表示该 bit 对应任务超时未签到） */
extern volatile uint32_t g_bsp_wdt_stale_mask;
extern volatile uint32_t g_bsp_wdt_feed_cnt;

void bsp_wdt_init(uint32_t now_ms);
void bsp_wdt_checkin(bsp_wdt_task_t task_id, uint32_t now_ms);
/* 返回 1 表示所有关键任务健康并允许喂狗（且硬件版执行 IWDG 刷新） */
uint8_t bsp_wdt_service(uint32_t now_ms);

#endif /* BSP_WDT_H */
