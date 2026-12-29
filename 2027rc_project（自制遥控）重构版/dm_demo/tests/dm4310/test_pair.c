#include "config.h"
#undef SUCTION_CALIBRATION_MODE
#define SUCTION_CALIBRATION_MODE 0u
#undef SUCTION_PAIR_AUTO_MODE
#define SUCTION_PAIR_AUTO_MODE 1u
/* 两轴状态机测试，复用生产实现和 HAL / RTOS 桩。 */
#define main Legacy_Test_Main
#include "test_dm4310.c"
#undef main

/** @brief 更新两轴反馈并运行一次任务逻辑。
 * @param tick_ms 时间，ms。@param p1_rad 1 号位置，rad。@param p2_rad 2 号位置，rad。 */
static void Feedback(uint32_t tick_ms, float p1_rad, float p2_rad)
{
    for (uint8_t i = 0u; i < 2u; i++)
    {
        dm4310_motor[i].feedback.initialized = 1u;
        dm4310_motor[i].feedback.last_rx_tick = tick_ms;
        dm4310_motor[i].feedback.status = 1u;
        dm4310_motor[i].feedback.pos_rad = (i == 0u) ? p1_rad : p2_rad;
    }
    Pair_Update(tick_ms);
}

/** @brief 验证两轴到位门控、停留、单轴回零、故障整组停用及无重复执行。
 * @return 0 表示主机验证通过，不代表硬件验收。 */
int main(void)
{
    float goal;
    assert(DM_ENABLE_TIMEOUT_MS == 10000u);
    Suction_Init();
    Pair_Update(0u); Pair_Update(2999u);
    assert(suction_single_phase == 0u);
    Suction_RequestRemoteAction(0x05u);
    assert(remote_action[0] == 0u);
    Pair_Update(3000u);
    assert(suction_single_phase == 1u);
    Feedback(3010u, 0.0f, 0.0f);
    assert(suction_single_phase == 2u);
    assert(dm4310_motor[0].mode == eDM4310_ANGLE_OMEGA && dm4310_motor[1].mode == eDM4310_ANGLE_OMEGA);
    memcpy(&goal, sent_data, 4);
    assert(sent_header.Identifier == 0x102u && goal == SUCTION_PICK_MOTOR2_RAD);
    Feedback(4000u, SUCTION_PICK_MOTOR1_RAD, 0.0f); Feedback(4300u, SUCTION_PICK_MOTOR1_RAD, 0.0f);
    assert(suction_single_phase == 2u);
    Feedback(4400u, SUCTION_PICK_MOTOR1_RAD, SUCTION_PICK_MOTOR2_RAD); Feedback(4600u, SUCTION_PICK_MOTOR1_RAD, SUCTION_PICK_MOTOR2_RAD);
    assert(suction_single_phase == 3u);
    Feedback(5599u, SUCTION_PICK_MOTOR1_RAD, SUCTION_PICK_MOTOR2_RAD);
    assert(suction_single_phase == 3u);
    Feedback(5600u, SUCTION_PICK_MOTOR1_RAD, SUCTION_PICK_MOTOR2_RAD);
    assert(suction_single_phase == 4u);
    Feedback(6000u, 0.0f, SUCTION_PICK_MOTOR2_RAD); Feedback(6200u, 0.0f, SUCTION_PICK_MOTOR2_RAD);
    assert(suction_single_phase == 5u);
    Feedback(6500u, 0.0f, SUCTION_PICK_MOTOR2_RAD);
    assert(suction_single_phase == 5u);
    memcpy(&goal, sent_data, 4);
    assert(sent_header.Identifier == 0x102u && goal == SUCTION_PICK_MOTOR2_RAD);
    {
        uint32_t previous_tx = dm4310_motor[1].tx_cnt;
        /* 模拟受重力偏离目标，完成阶段应继续续发原位置目标。 */
        Feedback(6510u, 0.0f, SUCTION_PICK_MOTOR2_RAD - 0.1f);
        memcpy(&goal, sent_data, 4);
        assert(suction_single_phase == 5u && goal == SUCTION_PICK_MOTOR2_RAD);
        assert(dm4310_motor[1].tx_cnt > previous_tx && sent_header.Identifier == 0x102u);
    }
    now = 6520u;
    Suction_RequestRemoteAction(0x05u);
    Suction_RequestRemoteAction(0x07u);
    Feedback(now, 0.0f, SUCTION_PICK_MOTOR2_RAD);
    assert(target_rad[0] == SUCTION_PICK_MOTOR1_RAD && target_rad[1] == 0.0f);
    memcpy(&goal, sent_data, 4);
    assert(sent_header.Identifier == 0x102u && goal == 0.0f);
    now = 6530u;
    Suction_RequestRemoteAction(0x04u);
    Suction_RequestRemoteAction(0x08u);
    Feedback(now, 0.0f, SUCTION_PICK_MOTOR2_RAD);
    assert(target_rad[0] == 0.0f && target_rad[1] == SUCTION_PICK_MOTOR2_RAD);
    for (uint8_t action = 9u; action <= 15u; action++) { Suction_RequestRemoteAction(action); }
    Feedback(6540u, 0.0f, SUCTION_PICK_MOTOR2_RAD);
    assert(target_rad[0] == 0.0f && target_rad[1] == SUCTION_PICK_MOTOR2_RAD);
    now = 6540u;
    Suction_RequestRemoteAction(0x05u);
    Feedback(6650u, 0.0f, SUCTION_PICK_MOTOR2_RAD);
    assert(target_rad[0] == 0.0f); /* 请求过期，不补动作。 */
    Pair_Update(6951u);
    assert(suction_single_phase == 6u);
    Feedback(7000u, 0.0f, SUCTION_PICK_MOTOR2_RAD);
    assert(suction_single_phase == 6u);
    Suction_Init(); Pair_Update(0u); Pair_Update(3000u);
    Pair_Update(3000u + 9999u);
    assert(suction_single_phase == 1u);
    Pair_Update(3000u + DM_ENABLE_TIMEOUT_MS);
    assert(suction_single_phase == 1u);
    Pair_Update(3001u + DM_ENABLE_TIMEOUT_MS);
    assert(suction_single_phase == 6u);
    Suction_Init(); Pair_Update(0u); Pair_Update(3000u); Feedback(3010u, 0.0f, 0.0f);
    Feedback(3011u + SUCTION_SINGLE_TIMEOUT_MS, 0.0f, 0.0f);
    assert(suction_single_phase == 6u);
    Suction_Init(); Pair_Update(0u); Pair_Update(3000u);
    free_level = 0u;
    Feedback(3010u, 0.0f, 0.0f);
    assert(suction_single_phase == 6u);
    puts("Two motor sequence tests passed");
    return 0;
}
