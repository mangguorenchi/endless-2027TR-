#include "DJI_C620.h"
#include "config.h"
#include <math.h>

/**
 * @brief 初始化 C620 电机，目标与电流均为零。
 * @param h 电机句柄；空指针不执行。
 * @param hcan 所属 FDCAN 总线句柄。
 * @param id 电调编号 1～8；底盘使用 1～4，夹爪使用 5。
 * @return 无。
 * @note 速度 PID 输入为转子 rpm，输出为电流原始计数。
 */
void DJI_C620_Init(DJI_C620_HandleTypeDef *h, FDCAN_HandleTypeDef *hcan, uint8_t id)
{
    if (h == NULL || hcan == NULL || id < 1u || id > 8u)
    {
        return;
    }
    h->hcan = hcan;
    h->id = id;
    h->angle = 0u;
    h->speed = 0;
    h->torque = 0;
    h->temp = 0u;
    h->last_feedback_ms = 0u;
    h->received_feedback = 0u;
    h->target_speed = 0.0f;
    h->target_current = 0;
    pid_param_init(&h->speed_pid, PID_Position, CHASSIS_CURRENT_LIMIT,
                   CHASSIS_PID_INTEGRAL_LIMIT, CHASSIS_PID_SEPARATE_RPM,
                   0.0f, 10000.0f, CHASSIS_PID_KP, CHASSIS_PID_KI, CHASSIS_PID_KD);
    pid_reset(&h->speed_pid);
    h->speed_pid.d_on_measure = 1u;
}

/**
 * @brief 校验并解析本电机的标准反馈帧。
 * @param h 电机句柄。
 * @param rx_header 接收帧头，须为标准数据帧且长度为 8 字节。
 * @param data 固定 8 字节大端反馈，顺序为角度、转速、电流、温度、保留。
 * @return 无；无效参数或其他 ID 的帧被忽略。
 */
void DJI_C620_GetFeedback(DJI_C620_HandleTypeDef *h, FDCAN_RxHeaderTypeDef *rx_header, uint8_t *data)
{
    if (h == NULL || rx_header == NULL || data == NULL)
    {
        return;
    }
    if (rx_header->IdType != FDCAN_STANDARD_ID ||
        rx_header->RxFrameType != FDCAN_DATA_FRAME ||
        rx_header->DataLength != FDCAN_DLC_BYTES_8 ||
        rx_header->Identifier != (0x200u + h->id))
    {
        return;
    }
    h->angle = (uint16_t)((data[0] << 8) | data[1]);
    h->speed = (int16_t)((data[2] << 8) | data[3]);
    h->torque = (int16_t)((data[4] << 8) | data[5]);
    h->temp = data[6];
    h->last_feedback_ms = HAL_GetTick();
    h->received_feedback = 1u;
}

/**
 * @brief 按来源参数计算速度环电流，并限制在 C620 协议范围。
 * @param h 电机句柄，目标单位 rpm，电流输出为 C620 原始计数。
 * @return 无；非有限目标使输出和 PID 历史归零。
 */
void DJI_C620_SpeedControl(DJI_C620_HandleTypeDef *h)
{
    float current;
    if (h == NULL)
    {
        return;
    }
    if (!isfinite(h->target_speed))
    {
        h->target_speed = 0.0f;
        h->target_current = 0;
        pid_reset(&h->speed_pid);
        return;
    }
    current = pid_calc(&h->speed_pid, h->target_speed, (float)h->speed);
    if (current > CHASSIS_CURRENT_LIMIT)
    {
        current = CHASSIS_CURRENT_LIMIT;
    }
    if (current < -CHASSIS_CURRENT_LIMIT)
    {
        current = -CHASSIS_CURRENT_LIMIT;
    }
    h->target_current = (int16_t)current;
}

/**
 * @brief 非阻塞提交四轮电流，并在 Bus-Off 时请求恢复。
 * @param motors 固定 4 个句柄，顺序 [LF, RF, RB, LB]，编号须为 1～4 且同总线。
 * @return 无；无效数组、空句柄或发送 FIFO 满时不提交。
 * @note Bus-Off 时清除待发送旧帧和全部电流，避免恢复后发出旧运动命令。
 */
void DJI_C620_SendCurrent(DJI_C620_HandleTypeDef **motors)
{
    __align(4) uint8_t data[8] = {0};
    __align(8) FDCAN_TxHeaderTypeDef tx = {0};
    FDCAN_ProtocolStatusTypeDef status = {0};
    if (motors == NULL)
    {
        return;
    }
    for (uint8_t i = 0u; i < 4u; i++)
    {
        if (motors[i] == NULL || motors[i]->hcan == NULL ||
            motors[i]->id < 1u || motors[i]->id > 4u || motors[i]->hcan != motors[0]->hcan)
        {
            return;
        }
    }
    if (HAL_FDCAN_GetProtocolStatus(motors[0]->hcan, &status) != HAL_OK)
    {
        return;
    }
    if (status.BusOff != 0u)
    {
        (void)HAL_FDCAN_AbortTxRequest(motors[0]->hcan, 0xFFFFFFFFu);
        for (uint8_t i = 0u; i < 4u; i++)
        {
            motors[i]->target_current = 0;
            motors[i]->received_feedback = 0u;
            pid_reset(&motors[i]->speed_pid);
        }
        CLEAR_BIT(motors[0]->hcan->Instance->CCCR, FDCAN_CCCR_INIT);
        return;
    }
    for (uint8_t i = 0u; i < 4u; i++)
    {
        uint8_t index = (uint8_t)((motors[i]->id - 1u) * 2u);
        int16_t current = motors[i]->target_current;
        data[index] = (uint8_t)(((uint16_t)current) >> 8);
        data[index + 1u] = (uint8_t)current;
    }
    tx.Identifier = 0x200u;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_GetTxFifoFreeLevel(motors[0]->hcan) > 0u)
    {
        (void)HAL_FDCAN_AddMessageToTxFifoQ(motors[0]->hcan, &tx, data);
    }
}
