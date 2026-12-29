#include <assert.h>
#include <stdio.h>
#include "main.h"
#include "DJI_C620.h"
#include "FreeRTOS.h"
#include "gripper.h"
DJI_C620_HandleTypeDef test_3508;
uint32_t __get_PRIMASK(void) { return 0u; }
void __disable_irq(void) {}
void __enable_irq(void) {}
void __set_PRIMASK(uint32_t p) { (void)p; }
uint32_t HAL_GetTick(void) { return 0u; }
void C620_GripperLift_Send(int16_t g, int16_t l) { (void)g; (void)l; }
TickType_t xTaskGetTickCount(void) { return 0u; }
void vTaskDelayUntil(TickType_t *p, uint32_t d) { (void)p; (void)d; }
#include "../../app/gripper.c"
static Gripper_Feedback_t f;
static int16_t Update(uint32_t now, int16_t rpm, int16_t current, int32_t encoder)
{
    f.frames++; f.last_tick = now; f.rpm = rpm; f.current = current; f.encoder = encoder;
    return Lift_Update(now, &f);
}
int main(void)
{
    int16_t out;
    Gripper_Feedback_t snapshot;
    Gripper_Init(0u);
    assert(LIFT_MOTOR_ID == 6u && GRIP_MOTOR_ID == 5u);
    assert(LIFT_HOME_DIRECTION == GRIP_DIRECTION);
    assert(Lift_Update(0u, &f) == 0 && lift_state == LIFT_WAITING);
    assert(Lift_Update(LIFT_WAIT_RX_MS, &f) == 0 && lift_fault == 1u);
    Gripper_Init(0u);
    Lift_OnFeedback(8190u, 0, 0, 1u);
    Lift_OnFeedback(2u, 0, 0, 2u);
    Lift_ReadFeedback(&snapshot);
    assert(snapshot.frames == 2u && snapshot.encoder == 4);
    /* Already on the bottom: ignore startup, require sustained measured load. */
    for (uint32_t t = 0u; t < 600u; t++)
    {
        out = Update(t, 0, LIFT_HOME_DIRECTION * LIFT_HOME_CURRENT, 0);
        assert(out >= -LIFT_HOME_CURRENT && out <= LIFT_HOME_CURRENT);
        if (t < LIFT_START_IGNORE_MS) { assert(lift_state == LIFT_HOMING); }
    }
    assert(lift_state == LIFT_HOMED && lift_output == 0);
    assert(Update(601u, 0, 0, 100) == 0 && lift_state == LIFT_HOMED);
    /* Moving under load must not count as a stop; stale feedback locks zero. */
    Gripper_Init(0u);
    for (uint32_t t = 0u; t < 600u; t++)
    { Update(t, LIFT_HOME_DIRECTION * 100, LIFT_HOME_DIRECTION * LIFT_HOME_CURRENT, (int32_t)t * 30); }
    assert(lift_state == LIFT_HOMING && lift_output * LIFT_HOME_DIRECTION > 0);
    for (uint32_t t = 600u; t < 900u; t++)
    { Update(t, 0, LIFT_HOME_DIRECTION * LIFT_HOME_CURRENT, 599 * 30); }
    assert(lift_state == LIFT_HOMED && lift_output == 0);
    Gripper_Init(0u);
    Update(599u, LIFT_HOME_DIRECTION * 100, 0, 0);
    assert(Lift_Update(599u + LIFT_RX_TIMEOUT_MS + 1u, &f) == 0 && lift_fault == 2u);
    assert(Update(800u, 0, 0, 0) == 0 && lift_state == LIFT_FAULT);
    /* No measured load: low speed alone cannot establish the bottom. */
    Gripper_Init(0u);
    for (uint32_t t = 0u; t < 600u; t++) { Update(t, 0, 0, 0); }
    assert(lift_state == LIFT_HOMING);
    assert(Update(LIFT_HOME_TIMEOUT_MS, 0, 0, 0) == 0 && lift_fault == 3u);
    /* Application PID histories must not interfere. */
    Gripper_Init(0u);
    pid_integral = 123.0f; pid_pre_error = 45.0f;
    Update(1u, 0, 0, 0);
    assert(pid_integral == 123.0f && pid_pre_error == 45.0f);
    assert(Lift_Update(2u, NULL) == 0 && lift_fault == 4u);
    /* Slider jog follows actual feedback with bounded lead. */
    {
        Gripper_Init(5000u);
        for (uint32_t t = 5000u; t < 5600u; t++) { Update(t, 0, LIFT_HOME_DIRECTION * LIFT_HOME_CURRENT, 0); }
        assert(lift_state == LIFT_HOMED && lift_home_valid == 1u);
        int32_t before = lift_target_encoder;
        Lift_JogSet(1);
        for (uint32_t t = 5600u; t < 5620u; t++) { out = Update(t, 0, 0, before); }
        assert(lift_jog_dir == 1);
        assert(lift_state == LIFT_HOLDING);
        assert(lift_target_encoder > before);
        assert(out > 0);
        int32_t advanced = lift_target_encoder;
        Lift_JogSet(0);
        Update(5620u, 0, 0, advanced);
        assert(lift_jog_dir == 0);
        assert(lift_target_encoder == advanced);
        /* Down jog stops at the homed bottom, never below it. */
        Lift_JogSet(-1);
        for (uint32_t t = 5621u; t < 6000u; t++) { Update(t, 0, 0, lift_home_encoder); }
        assert(lift_target_encoder == lift_home_encoder);
        /* Up jog stops at the ball travel limit instead of the mechanical stop. */
        Lift_JogSet(1);
        int32_t top = lift_home_encoder - LIFT_HOME_DIRECTION * Lift_OutputTurnsToCounts(LIFT_BALL_TURNS);
        Update(6000u, 0, 0, top);
        assert(lift_target_encoder == top);
        /* A held preset height can be jogged downward. */
        grab_state = GRAB_HOLDING;
        int32_t held = lift_target_encoder;
        Lift_JogSet(-1);
        Update(46000u, 0, 0, held);
        assert(lift_target_encoder < held);
        grab_state = GRAB_IDLE;
        /* Any grab request cancels the jog immediately. */
        Lift_JogSet(1);
        Gripper_RequestClamp();
        GripperLift_Update(46100u, &f, &f);
        assert(lift_jog_dir == 0);
    }
    puts("Lift homing tests passed");
    return 0;
}
