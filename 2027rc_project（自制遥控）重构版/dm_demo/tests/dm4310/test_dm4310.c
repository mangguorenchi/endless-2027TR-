/* 主机测试：直接编译生产实现，HAL 和 RTOS 使用桩；不加入 Keil 固件。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "fdcan.h"
FDCAN_HandleTypeDef hfdcan2;
static uint32_t now, free_level = 1;
static FDCAN_TxHeaderTypeDef sent_header;
static uint8_t sent_data[8];
static uint8_t motor_sent_data[3][8];
uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t value) { (void)value; }
void Error_Handler(void) { assert(0); }
uint32_t osKernelGetTickCount(void) { return now; }
uint32_t osKernelGetTickFreq(void) { return 1000; }
int osDelayUntil(uint32_t tick) { now = tick; return 0; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h) { (void)h; return free_level; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *hdr, const uint8_t *data)
{
    (void)h; sent_header = *hdr; memcpy(sent_data, data, hdr->DataLength);
    if (hdr->Identifier >= 0x101u && hdr->Identifier <= 0x103u)
    { memcpy(motor_sent_data[hdr->Identifier - 0x101u], data, hdr->DataLength); }
    return HAL_OK;
}
#include "../../bsp/uper/DM4310.c"
#define __remote_Rx_H
uint8_t Remote_IsEmergencyStopped(void) { return 0u; }
#include "../../app/suction.c"

/** @brief 反馈、特殊帧、浮点组帧和失败路径检查。@return 无。 */
static void Protocol_Test(void)
{
    DM4310_HandleTypeDef *m;
    FDCAN_RxHeaderTypeDef hdr = {1, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 8};
    uint8_t data[8] = {0x11, 0xea, 0x60, 0x7f, 0xf7, 0xff, 30, 31};
    float p, v;
    Suction_Init(); m = &dm4310_motor[0];
    assert(m->tx_cnt == 0 && m->tx_id == 0x101);
    assert(DM4310_Enable(m) == HAL_OK && sent_data[7] == 0xfc && sent_header.Identifier == 0x101);
    assert(DM4310_Disable(m) == HAL_OK && sent_data[7] == 0xfd);
    assert(DM4310_Clear_Error(m) == HAL_OK && sent_data[7] == 0xfb);
    assert(DM4310_Save_Zero(m) == HAL_OK && sent_data[7] == 0xfe);
    assert(DM4310_AngleOmegaMode(m, -3.4f, -1.5f) == HAL_OK);
    memcpy(&p, sent_data, 4); memcpy(&v, sent_data + 4, 4);
    assert(p == -3.4f && v == 1.5f && sent_header.DataLength == 8);
    assert(DM4310_AngleOmegaMode(m, NAN, 1) == HAL_ERROR);
    free_level = 0; assert(DM4310_Enable(m) == HAL_BUSY); free_level = 1;
    DM4310_Get_MotorData(m, &hdr, data, 1);
    assert(m->feedback.total_round == 0 && m->feedback.raw_encoder == 60000);
    assert(m->feedback.vel_radps == 0 && m->feedback.torque_nm == 0);
    data[1] = 0; data[2] = 100; DM4310_Get_MotorData(m, &hdr, data, 2);
    assert(m->feedback.total_round == 1);
    data[1] = 0xea; data[2] = 0x60; DM4310_Get_MotorData(m, &hdr, data, 3);
    assert(m->feedback.total_round == 0);
    hdr.Identifier = 0x201; DM4310_Get_MotorData(m, &hdr, data, 4);
    assert(m->feedback.rx_cnt == 3);
    hdr.Identifier = 0; hdr.DataLength = 4; DM4310_Get_MotorData(m, &hdr, data, 4);
    assert(m->feedback.rx_cnt == 3);
    hdr.DataLength = 8; DM4310_Get_MotorData(m, &hdr, data, 4);
    assert(m->feedback.rx_cnt == 4);
    DM4310_Set_Mode(m, eDM4310_MIT);
    assert(DM4310_MITMode(m, 0, 0, 0, 0, 0) == HAL_OK);
    { const uint8_t expected[8] = {0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
      assert(memcmp(sent_data, expected, 8) == 0); }
    DM4310_Set_Mode(m, eDM4310_OMEGA);
    assert(DM4310_OmegaMode(m, 100) == HAL_OK && sent_header.Identifier == 0x201);
    memcpy(&v, sent_data, 4); assert(v == 30 && sent_header.DataLength == 4);
}

/** @brief 验证双轴启动等待、独立归零、两轴到位遥控门控和故障保护。 */
static void Manual_Test(void)
{
    float goal;
    Suction_Init();
    Manual_Update(0u); Manual_Update(2999u);
    assert(manual_started[0] == 0u && manual_started[1] == 0u);
    Manual_Update(3000u);
    assert(manual_started[0] == 1u && manual_started[1] == 0u);
    Manual_Update(SUCTION_MOTOR2_BOOT_WAIT_MS - 1u);
    assert(manual_started[1] == 0u);
    Manual_Update(SUCTION_MOTOR2_BOOT_WAIT_MS);
    assert(manual_started[1] == 1u && suction_armed == 0u);
    Manual_Update(60000u);
    assert(suction_fault[0] == 0u && suction_fault[1] == 0u && suction_armed == 0u);
    for (uint8_t i = 0u; i < 2u; i++)
    {
        dm4310_motor[i].feedback.initialized = 1u;
        dm4310_motor[i].feedback.status = 0u;
        dm4310_motor[i].feedback.pos_rad = 0.7f;
        dm4310_motor[i].feedback.last_rx_tick = 60010u;
    }
    Manual_Update(60010u);
    assert(motor_sent_data[0][7] == 0xfcu && motor_sent_data[1][7] == 0xfcu);
    assert(manual_captured[0] == 1u && manual_captured[1] == 1u);
    for (uint8_t i = 0u; i < 2u; i++)
    {
        dm4310_motor[i].feedback.status = 1u;
        dm4310_motor[i].feedback.last_rx_tick = 60020u;
    }
    Manual_Update(60020u);
    assert(target_rad[0] == 0.0f && target_rad[1] == 0.0f && suction_armed == 0u);
    now = 60030u;
    Suction_RequestRemoteAction(0x05u); Suction_RequestRemoteAction(0x08u);
    assert(remote_action[0] == 0u && remote_action[1] == 0u);
    dm4310_motor[0].feedback.pos_rad = 0.0f;
    Manual_Update(60030u);
    Manual_Update(60230u);
    assert(manual_home_done[0] == 1u && manual_home_done[1] == 0u && suction_armed == 0u);
    for (uint8_t i = 0u; i < 2u; i++)
    { dm4310_motor[i].feedback.last_rx_tick = 60240u; }
    dm4310_motor[1].feedback.pos_rad = 0.0f;
    Manual_Update(60240u); Manual_Update(60440u);
    assert(suction_armed == 1u && suction_boot_phase == SUCTION_BOOT_DONE);
    now = 60450u;
    Suction_RequestRemoteAction(0x05u); Suction_RequestRemoteAction(0x08u);
    assert(remote_action[0] == 2u && remote_action[1] == 2u);
    Manual_Update(now);
    assert(target_rad[0] == SUCTION_PICK_MOTOR1_RAD && target_rad[1] == SUCTION_PICK_MOTOR2_RAD);
    memcpy(&goal, motor_sent_data[1], 4);
    assert(goal == SUCTION_PICK_MOTOR2_RAD);
    Suction_RequestRemoteAction(0x04u); Suction_RequestRemoteAction(0x07u);
    Manual_Update(now + 10u);
    assert(target_rad[0] == 0.0f && target_rad[1] == 0.0f);
    Manual_Update(60240u + DM_RX_TIMEOUT_MS + 1u);
    assert(suction_fault[0] == 1u && suction_fault[1] == 1u && suction_armed == 0u);
    assert(suction_boot_phase == SUCTION_BOOT_FAULT && sent_data[7] == 0xfdu);
    Suction_Init(); Manual_Update(0u); Manual_Update(SUCTION_MOTOR2_BOOT_WAIT_MS);
    dm4310_motor[1].feedback.initialized = 1u;
    dm4310_motor[1].feedback.status = 1u;
    dm4310_motor[1].feedback.pos_rad = 0.7f;
    dm4310_motor[1].feedback.last_rx_tick = SUCTION_MOTOR2_BOOT_WAIT_MS + 10u;
    Manual_Update(SUCTION_MOTOR2_BOOT_WAIT_MS + 10u);
    dm4310_motor[1].feedback.last_rx_tick = SUCTION_MOTOR2_BOOT_WAIT_MS + 11u + SUCTION_SINGLE_TIMEOUT_MS;
    Manual_Update(SUCTION_MOTOR2_BOOT_WAIT_MS + 11u + SUCTION_SINGLE_TIMEOUT_MS);
    assert(suction_fault[0] == 0u && suction_fault[1] == 1u && suction_armed == 0u);
}

/** @brief 主机测试入口。@return 0 通过。 */
int main(void)
{
    Protocol_Test(); Manual_Test();
    puts("DM4310 protocol and manual action tests passed");
    return 0;
}
