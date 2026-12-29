#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "main.h"
#include "DJI_C620.h"
static uint32_t tick, aborted;
static uint8_t tx_data[8];
static TestCAN instance;
static FDCAN_HandleTypeDef can = {&instance};
static DJI_C620_HandleTypeDef wheel[4];
static DJI_C620_HandleTypeDef *motors[4] = {&wheel[0], &wheel[1], &wheel[2], &wheel[3]};
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0u; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t v) { (void)v; }
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t mask)
{ (void)h; (void)mask; aborted++; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *s)
{ (void)h; s->BusOff = 0u; return HAL_OK; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h) { (void)h; return 8u; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *hdr, const uint8_t *data)
{ (void)h; assert(hdr->Identifier == 0x200u); memcpy(tx_data, data, 8u); return HAL_OK; }
#include "../../bsp/chassis/pid.c"
#include "../../bsp/uper/DJI_C620.c"
static void Reset(void)
{
    const Chassis_FaultRecord_t empty = {0};
    chassis_first_fault = empty;
    memset(guard_pending, 0, sizeof(guard_pending));
    tick = 0u; aborted = 0u;
    for (uint8_t i = 0u; i < 4u; i++)
    {
        DJI_C620_Init(motors[i], &can, (i == 0u) ? 3u : ((i == 2u) ? 1u : i + 1u));
        wheel[i].received_feedback = 1u;
        wheel[i].target_speed = 1000.0f;
        wheel[i].speed = 1000;
        wheel[i].target_current = 1000;
    }
}
static void Guard(uint32_t now)
{
    tick = now;
    for (uint8_t i = 0u; i < 4u; i++) { wheel[i].last_feedback_ms = now; }
    DJI_C620_ChassisGuard(motors, now);
}
static void AssertStopped(uint8_t reason)
{
    assert(chassis_first_fault.latched == 1u && chassis_first_fault.motor_id == 3u);
    assert(chassis_first_fault.reason == reason && aborted == 1u);
    for (uint8_t i = 0u; i < 4u; i++)
    { assert(wheel[i].target_current == 0 && wheel[i].target_speed == 0.0f); }
    DJI_C620_SendCurrent(motors);
    for (uint8_t i = 0u; i < 8u; i++) { assert(tx_data[i] == 0u); }
}
int main(void)
{
    Reset(); Guard(0u); Guard(10000u); assert(chassis_first_fault.latched == 0u);
    /* Short overspeed transient clears its own timer. */
    wheel[0].speed = 4000; Guard(10010u); Guard(10209u);
    assert(chassis_first_fault.latched == 0u);
    wheel[0].speed = 1000; Guard(10210u);
    wheel[0].speed = 4000; Guard(10300u); Guard(10499u);
    assert(chassis_first_fault.latched == 0u);
    Guard(10500u); AssertStopped(CHASSIS_FAULT_OVERSPEED);
    wheel[0].target_speed = 2000; wheel[0].target_current = 16000;
    Guard(11000u); AssertStopped(CHASSIS_FAULT_OVERSPEED); /* Latch persists. */
    assert(chassis_first_fault.tick_ms == 10500u);
    /* Send path also overrides a later accidental nonzero write. */
    wheel[0].target_current = 1000; DJI_C620_SendCurrent(motors);
    for (uint8_t i = 0u; i < 8u; i++) { assert(tx_data[i] == 0u); }
    Reset(); wheel[0].speed = -1000; Guard(0u); Guard(199u);
    assert(chassis_first_fault.latched == 0u);
    Guard(200u); AssertStopped(CHASSIS_FAULT_REVERSE);
    Reset(); wheel[0].speed = 0; wheel[0].target_current = 15000;
    Guard(0u); Guard(499u); assert(chassis_first_fault.latched == 0u);
    Guard(500u); AssertStopped(CHASSIS_FAULT_STALL);
    Reset(); wheel[0].target_speed = NAN; Guard(0u); AssertStopped(CHASSIS_FAULT_INVALID);
    Reset(); wheel[0].speed = 9500; Guard(0u); AssertStopped(CHASSIS_FAULT_INVALID);
    Reset(); tick = 101u;
    for (uint8_t i = 1u; i < 4u; i++) { wheel[i].last_feedback_ms = tick; }
    DJI_C620_ChassisGuard(motors, tick); AssertStopped(CHASSIS_FAULT_FEEDBACK);
    /* A disconnected, never-seen test motor does not look like lost runtime feedback. */
    Reset(); wheel[0].received_feedback = 0u; wheel[0].target_speed = 0; wheel[0].target_current = 0;
    Guard(10000u); assert(chassis_first_fault.latched == 0u);
    /* Timer handles uint32 wraparound. */
    Reset(); wheel[0].speed = 4000; Guard(UINT32_MAX - 99u); Guard(100u);
    AssertStopped(CHASSIS_FAULT_OVERSPEED);
    puts("Chassis guard tests passed");
    return 0;
}
