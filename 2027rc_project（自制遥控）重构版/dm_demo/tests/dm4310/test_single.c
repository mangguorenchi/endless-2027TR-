#include "config.h"
#undef SUCTION_PAIR_AUTO_MODE
#define SUCTION_PAIR_AUTO_MODE 0u
#include "config.h"
#undef SUCTION_CALIBRATION_MODE
#define SUCTION_CALIBRATION_MODE 1u
#undef SUCTION_SINGLE_AUTO_MODE
#define SUCTION_SINGLE_AUTO_MODE 1u
/* 复用生产驱动、任务实现及 HAL / RTOS 桩。 */
#define main Legacy_Test_Main
#include "test_dm4310.c"
#undef main

/** @brief 更新模拟反馈，保持状态与时间一致。
 * @param tick_ms 毫秒。@param position_rad 反馈位置，rad。 */
static void Feedback(uint32_t tick_ms, float position_rad)
{
    dm4310_motor[SUCTION_CAL_MOTOR_INDEX].feedback.initialized = 1u;
    dm4310_motor[SUCTION_CAL_MOTOR_INDEX].feedback.status = 1u;
    dm4310_motor[SUCTION_CAL_MOTOR_INDEX].feedback.last_rx_tick = tick_ms;
    dm4310_motor[SUCTION_CAL_MOTOR_INDEX].feedback.pos_rad = position_rad;
    Single_Update(tick_ms);
}

/** @brief 验证等待、到位停留、回零保持以及超时锁定。@return 0 通过。 */
int main(void)
{
    float goal;
    Suction_Init();
    Single_Update(0u);
    Single_Update(2999u);
    assert(suction_single_phase == 0u && sent_data[7] == 0xfdu);
    Single_Update(3000u);
    assert(suction_single_phase == 1u);
    Feedback(3010u, 0.0f);
    memcpy(&goal, sent_data, 4);
    assert(suction_single_phase == 2u && goal == SUCTION_SINGLE_TARGET_RAD &&
           sent_header.Identifier == dm4310_motor[SUCTION_CAL_MOTOR_INDEX].tx_id);
    Feedback(4000u, SUCTION_SINGLE_TARGET_RAD);
    Feedback(4199u, SUCTION_SINGLE_TARGET_RAD);
    assert(suction_single_phase == 2u);
    Feedback(4200u, SUCTION_SINGLE_TARGET_RAD);
    assert(suction_single_phase == 3u);
    Feedback(5199u, SUCTION_SINGLE_TARGET_RAD);
    assert(suction_single_phase == 3u);
    Feedback(5200u, SUCTION_SINGLE_TARGET_RAD);
    memcpy(&goal, sent_data, 4);
    assert(suction_single_phase == 4u && goal == 0.0f);
    Feedback(6000u, 0.0f);
    Feedback(6200u, 0.0f);
    assert(suction_single_phase == 5u);
    Feedback(6300u, 0.0f);
    assert(suction_single_phase == 5u);
    Single_Update(6601u);
    assert(suction_single_phase == 6u && sent_data[7] == 0xfdu);
    Feedback(6700u, 0.0f);
    assert(suction_single_phase == 6u);
    Suction_Init(); Single_Update(0u); Single_Update(3000u);
    Single_Update(3000u + DM_ENABLE_TIMEOUT_MS);
    assert(suction_single_phase == 1u);
    Single_Update(3001u + DM_ENABLE_TIMEOUT_MS);
    assert(suction_single_phase == 1u);
    Single_Update(60000u);
    assert(suction_single_phase == 1u);
    dm4310_motor[SUCTION_CAL_MOTOR_INDEX].feedback.initialized = 1u;
    dm4310_motor[SUCTION_CAL_MOTOR_INDEX].feedback.status = 0u;
    dm4310_motor[SUCTION_CAL_MOTOR_INDEX].feedback.last_rx_tick = 60010u;
    Single_Update(60010u);
    assert(suction_single_phase == 1u && sent_data[7] == 0xfcu);
    Feedback(60020u, 0.0f);
    assert(suction_single_phase == 2u);
    Suction_Init(); Single_Update(0u); Single_Update(3000u);
    Feedback(3010u, 0.0f);
    Feedback(3011u + SUCTION_SINGLE_TIMEOUT_MS, 0.0f);
    assert(suction_single_phase == 6u);
    Suction_Init(); Single_Update(0u); Single_Update(3000u);
    free_level = 0u;
    Feedback(3010u, 0.0f);
    assert(suction_single_phase == 6u);
    puts("Single motor automatic cycle tests passed");
    return 0;
}
