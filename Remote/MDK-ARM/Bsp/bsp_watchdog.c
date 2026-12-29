#include "bsp_watchdog.h"
#include "stm32f1xx_hal.h"

#define BSP_IWDG_KEY_UNLOCK 0x5555U
#define BSP_IWDG_KEY_RELOAD 0xAAAAU
#define BSP_IWDG_KEY_START  0xCCCCU
#define BSP_IWDG_WAIT_LIMIT 50000U

void bsp_watchdog_init(void)
{
    uint32_t guard;

    /* Freeze IWDG when core is halted under SWD debugger */
    DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;

    /* LSI ~40 kHz / 32 = 1250 Hz; RLR = 625 => ~500 ms timeout (333..667 ms across LSI tolerance) */
    IWDG->KR = BSP_IWDG_KEY_UNLOCK;

    guard = BSP_IWDG_WAIT_LIMIT;
    while ((IWDG->SR & IWDG_SR_PVU) != 0U && guard > 0U)
    {
        guard--;
    }
    IWDG->PR = 3U; /* Prescaler /32 */

    guard = BSP_IWDG_WAIT_LIMIT;
    while ((IWDG->SR & IWDG_SR_RVU) != 0U && guard > 0U)
    {
        guard--;
    }
    IWDG->RLR = 625U;

    guard = BSP_IWDG_WAIT_LIMIT;
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U && guard > 0U)
    {
        guard--;
    }

    IWDG->KR = BSP_IWDG_KEY_RELOAD;
    IWDG->KR = BSP_IWDG_KEY_START;
}

void bsp_watchdog_feed(void)
{
    IWDG->KR = BSP_IWDG_KEY_RELOAD;
}
