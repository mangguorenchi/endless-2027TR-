#include "config.h"
#undef SUCTION_CALIBRATION_MODE
#define SUCTION_CALIBRATION_MODE 1u
/* 复用 HAL / RTOS 桩，仅执行标定流程测试，旧动作测试不在此入口运行。 */
#include "config.h"
#undef SUCTION_SINGLE_AUTO_MODE
#define SUCTION_SINGLE_AUTO_MODE 0u
#undef SUCTION_PAIR_AUTO_MODE
#define SUCTION_PAIR_AUTO_MODE 0u
#define main Legacy_Test_Main
#include "test_dm4310.c"
#undef main

/** @brief 验证手动开启、零力矩字节、掉线停用与单次存零门控。
 * @return 0 表示主机测试通过，不能代表硬件验证。 */
int main(void)
{
    DM4310_HandleTypeDef *motor;
    const uint8_t zero_torque[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
    Suction_Init();
    motor = &dm4310_motor[SUCTION_CAL_MOTOR_INDEX];
    assert(motor->mode == eDM4310_MIT && suction_cal_enable == 0u);
    Calibration_Update(0u);
    assert(sent_header.Identifier == motor->can_id && sent_data[7] == 0xfdu);
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    {
        if (i != SUCTION_CAL_MOTOR_INDEX) { assert(dm4310_motor[i].tx_cnt == 1u); }
    }
    suction_cal_save_request = 1u;
    Calibration_Update(10u);
    assert(suction_cal_save_result == 2u && suction_cal_save_request == 0u);
    motor->feedback.initialized = 1u;
    motor->feedback.status = 0u;
    motor->feedback.last_rx_tick = 20u;
    suction_cal_enable = 1u;
    Calibration_Update(20u);
    assert(sent_data[7] == 0xfcu && suction_cal_state == 1u);
    motor->feedback.status = 1u;
    motor->feedback.last_rx_tick = 30u;
    Calibration_Update(30u);
    assert(suction_cal_state == 2u && memcmp(sent_data, zero_torque, 8) == 0);
    suction_cal_save_request = 1u;
    Calibration_Update(40u);
    assert(suction_cal_save_result == 2u);
    Calibration_Update(30u + DM_RX_TIMEOUT_MS + 1u);
    assert(suction_cal_enable == 0u && suction_cal_state == 3u && sent_data[7] == 0xfdu);
    motor->feedback.status = 0u;
    motor->feedback.last_rx_tick = 400u;
    suction_cal_save_request = 1u;
    Calibration_Update(400u);
    assert(suction_cal_state == 0u && suction_cal_save_result == 1u);
    assert(sent_header.Identifier == motor->can_id && sent_data[7] == 0xfeu);
    Calibration_Update(410u);
    assert(sent_data[7] == 0xfdu && suction_cal_save_request == 0u);
    free_level = 0u;
    suction_cal_save_request = 1u;
    Calibration_Update(420u);
    assert(suction_cal_save_result == 3u && suction_cal_save_request == 0u);
    free_level = 1u;
    Suction_Init();
    suction_cal_enable = 1u;
    Calibration_Update(0u);
    Calibration_Update(DM_ENABLE_TIMEOUT_MS + 1u);
    assert(suction_cal_enable == 0u && suction_cal_state == 3u);
    puts("Calibration tests passed");
    return 0;
}
