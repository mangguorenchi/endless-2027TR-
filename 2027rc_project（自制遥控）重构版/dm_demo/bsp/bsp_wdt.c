#include "bsp_wdt.h"
#include "robot_config.h"
#include "robot_crit.h"
#if !defined(ROBOT_HOST_TEST)
#include "iwdg.h"
#endif

static volatile uint32_t s_task_tick[BSP_WDT_TASK_COUNT];
static volatile uint8_t s_task_seen[BSP_WDT_TASK_COUNT];
static uint32_t s_boot_ms = 0u;
static uint32_t s_last_feed_ms = 0u;

volatile uint32_t g_bsp_wdt_stale_mask = 0u;
volatile uint32_t g_bsp_wdt_feed_cnt = 0u;

void bsp_wdt_init(uint32_t now_ms)
{
    uint8_t i;
    uint32_t irq = robot_irq_save();
    for (i = 0u; i < (uint8_t)BSP_WDT_TASK_COUNT; i++)
    {
        s_task_tick[i] = now_ms;
        s_task_seen[i] = 0u;
    }
    s_boot_ms = now_ms;
    s_last_feed_ms = now_ms;
    g_bsp_wdt_stale_mask = 0u;
    g_bsp_wdt_feed_cnt = 0u;
    robot_irq_restore(irq);
}

void bsp_wdt_checkin(bsp_wdt_task_t task_id, uint32_t now_ms)
{
    uint32_t irq;
    if ((uint8_t)task_id >= (uint8_t)BSP_WDT_TASK_COUNT)
    {
        return;
    }
    irq = robot_irq_save();
    s_task_tick[task_id] = now_ms;
    s_task_seen[task_id] = 1u;
    robot_irq_restore(irq);
}

uint8_t bsp_wdt_service(uint32_t now_ms)
{
    uint8_t i;
    uint32_t stale_mask = 0u;
    uint8_t in_grace = (uint8_t)(robot_elapsed_ms(now_ms, s_boot_ms) < ROBOT_WDT_BOOT_GRACE_MS);

    if (in_grace == 0u)
    {
        uint32_t irq = robot_irq_save();
        for (i = 0u; i < (uint8_t)BSP_WDT_TASK_COUNT; i++)
        {
            if (s_task_seen[i] == 0u ||
                robot_elapsed_ms(now_ms, s_task_tick[i]) > ROBOT_WDT_TASK_TIMEOUT_MS)
            {
                stale_mask |= (1u << i);
            }
        }
        robot_irq_restore(irq);
    }

    g_bsp_wdt_stale_mask = stale_mask;
    if (stale_mask != 0u)
    {
        return 0u;
    }

    if (robot_elapsed_ms(now_ms, s_last_feed_ms) >= ROBOT_WDT_FEED_PERIOD_MS)
    {
        s_last_feed_ms = now_ms;
        g_bsp_wdt_feed_cnt++;
#if !defined(ROBOT_HOST_TEST)
        (void)HAL_IWDG_Refresh(&hiwdg1);
#endif
        return 1u;
    }
    return 0u;
}
