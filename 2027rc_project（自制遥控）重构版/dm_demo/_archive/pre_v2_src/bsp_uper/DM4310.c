#include "DM4310.h"
#include <math.h>
#include <string.h>

/** @brief 限幅有限浮点数。@param x 输入。@param low 下限。@param high 上限。@return 限幅值。 */
static float Clamp(float x, float low, float high)
{
    if (x < low) { return low; }
    if (x > high) { return high; }
    return x;
}

/** @brief 按源工程中心偏置量化，保留既有参数行为。
 * @param x 输入值。@param max 正向量程。@param center 零点编码。
 * @param top 最大编码。@return 限幅后的编码。 */
static uint16_t Encode(float x, float max, uint16_t center, uint16_t top)
{
    float value = x / max * (float)(top - center) + (float)center;
    return (uint16_t)Clamp(value, 0.0f, (float)top);
}

/** @brief 非阻塞提交经典 CAN 标准数据帧。
 * @param motor 句柄。@param data 数据。@param len 固定为 4 或 8 字节。
 * @return HAL 状态，FIFO 满返回 HAL_BUSY。 */
static HAL_StatusTypeDef Send(DM4310_HandleTypeDef *motor, const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef header = {0};
    HAL_StatusTypeDef result;
    if (motor == NULL || motor->hfdcan == NULL || data == NULL) { return HAL_ERROR; }
    header.Identifier = motor->tx_id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = (len == 4u) ? FDCAN_DLC_BYTES_4 : FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_GetTxFifoFreeLevel(motor->hfdcan) == 0u)
    {
        motor->err_cnt++;
        return HAL_BUSY;
    }
    result = HAL_FDCAN_AddMessageToTxFifoQ(motor->hfdcan, &header, data);
    if (result == HAL_OK) { motor->tx_cnt++; }
    else { motor->err_cnt++; }
    return result;
}

/** @brief 发送特殊命令。@param motor 句柄。@param cmd 命令尾字节。@return HAL 状态。 */
static HAL_StatusTypeDef Special(DM4310_HandleTypeDef *motor, uint8_t cmd)
{
    uint8_t data[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0};
    data[7] = cmd;
    return Send(motor, data, 8u);
}

/** @brief 初始化软件状态。@param motor 句柄。@param hfdcan 总线。@param can_id 1～15。 */
void DM4310_Init(DM4310_HandleTypeDef *motor, FDCAN_HandleTypeDef *hfdcan, uint8_t can_id)
{
    if (motor == NULL) { return; }
    memset(motor, 0, sizeof(*motor));
    if (hfdcan == NULL || can_id == 0u || can_id > 15u) { return; }
    motor->hfdcan = hfdcan;
    motor->can_id = can_id;
    DM4310_Set_Mode(motor, eDM4310_ANGLE_OMEGA);
}

/** @brief 设置软件模式。@param motor 句柄。@param mode 受支持模式。 */
void DM4310_Set_Mode(DM4310_HandleTypeDef *motor, DM4310_Mode_e mode)
{
    if (motor == NULL) { return; }
    if (mode != eDM4310_MIT && mode != eDM4310_ANGLE_OMEGA && mode != eDM4310_OMEGA) { return; }
    motor->mode = mode;
    motor->tx_id = (uint16_t)((uint16_t)mode + motor->can_id);
}

/** @brief 使能。@param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_Enable(DM4310_HandleTypeDef *motor) { return Special(motor, 0xfcu); }
/** @brief 失能。@param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_Disable(DM4310_HandleTypeDef *motor) { return Special(motor, 0xfdu); }
/** @brief 手动清错。@param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_Clear_Error(DM4310_HandleTypeDef *motor) { return Special(motor, 0xfbu); }
/** @brief 手动存零。@param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_Save_Zero(DM4310_HandleTypeDef *motor) { return Special(motor, 0xfeu); }

/** @brief 位置速度模式组帧。@param motor 句柄。@param pos_rad rad。
 * @param vel_radps rad/s。@return HAL 状态。@note STM32 使用小端 IEEE 754 float。 */
HAL_StatusTypeDef DM4310_AngleOmegaMode(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps)
{
    uint8_t data[8];
    if (motor == NULL || motor->mode != eDM4310_ANGLE_OMEGA ||
        !isfinite(pos_rad) || !isfinite(vel_radps) || motor->angle_max_rad <= 0.0f ||
        motor->omega_max_radps <= 0.0f) { return HAL_ERROR; }
    pos_rad = Clamp(pos_rad, -motor->angle_max_rad, motor->angle_max_rad);
    vel_radps = Clamp(fabsf(vel_radps), 0.0f, motor->omega_max_radps);
    memcpy(data, &pos_rad, sizeof(float));
    memcpy(data + 4, &vel_radps, sizeof(float));
    return Send(motor, data, 8u);
}

/** @brief 速度模式组帧。@param motor 句柄。@param vel_radps rad/s。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_OmegaMode(DM4310_HandleTypeDef *motor, float vel_radps)
{
    uint8_t data[4];
    if (motor == NULL || motor->mode != eDM4310_OMEGA || !isfinite(vel_radps) ||
        motor->omega_max_radps <= 0.0f) { return HAL_ERROR; }
    vel_radps = Clamp(vel_radps, -motor->omega_max_radps, motor->omega_max_radps);
    memcpy(data, &vel_radps, sizeof(float));
    return Send(motor, data, 4u);
}

/** @brief MIT 模式组帧。@param motor 句柄。@param pos_rad rad。@param vel_radps rad/s。
 * @param kp 0～500。@param kd 0～5。@param torque_nm N·m。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_MITMode(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps,
                               float kp, float kd, float torque_nm)
{
    uint8_t data[8];
    uint16_t p, v, t, k_p, k_d;
    if (motor == NULL || motor->mode != eDM4310_MIT || !isfinite(pos_rad) ||
        !isfinite(vel_radps) || !isfinite(kp) || !isfinite(kd) || !isfinite(torque_nm) ||
        motor->angle_max_rad <= 0.0f || motor->omega_max_radps <= 0.0f ||
        motor->torque_max_nm <= 0.0f) { return HAL_ERROR; }
    p = Encode(pos_rad, motor->angle_max_rad, 0x7fff, 65535);
    v = Encode(vel_radps, motor->omega_max_radps, 0x7ff, 4095);
    t = Encode(torque_nm, motor->torque_max_nm, 0x7ff, 4095);
    k_p = Encode(Clamp(kp, 0, 500), 500, 0, 4095);
    k_d = Encode(Clamp(kd, 0, 5), 5, 0, 4095);
    data[0] = (uint8_t)(p >> 8); data[1] = (uint8_t)p;
    data[2] = (uint8_t)(v >> 4); data[3] = (uint8_t)((v << 4) | (k_p >> 8));
    data[4] = (uint8_t)k_p; data[5] = (uint8_t)(k_d >> 4);
    data[6] = (uint8_t)((k_d << 4) | (t >> 8)); data[7] = (uint8_t)t;
    return Send(motor, data, 8u);
}

/** @brief 解析反馈并累计量程回绕，第一帧只建立基准。
 * @param motor 句柄。@param header 帧头。@param data 固定 8 字节。@param now_ms 毫秒。
 * @note 回绕长度为协议量程，不是机械一圈；断电丢失多圈累计。 */
void DM4310_Get_MotorData(DM4310_HandleTypeDef *motor, const FDCAN_RxHeaderTypeDef *header,
                         const uint8_t data[8], uint32_t now_ms)
{
    DM4310_Feedback_t f;
    uint16_t raw, vel, torque;
    int32_t delta;
    if (motor == NULL || header == NULL || data == NULL || motor->hfdcan == NULL) { return; }
    if (header->IdType != FDCAN_STANDARD_ID || header->RxFrameType != FDCAN_DATA_FRAME ||
        header->DataLength != FDCAN_DLC_BYTES_8 ||
        (header->Identifier != 0u && header->Identifier != motor->can_id) ||
        (data[0] & 0x0fu) != motor->can_id) { return; }
    f = motor->feedback;
    raw = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
    if (f.initialized != 0u)
    {
        delta = (int32_t)raw - (int32_t)f.pre_encoder;
        if (delta < -32768) { f.total_round++; }
        else if (delta > 32768) { f.total_round--; }
    }
    f.initialized = 1u;
    f.raw_encoder = raw;
    f.pre_encoder = raw;
    f.total_encoder = f.total_round * 65536 + (int32_t)raw - 32767;
    f.pos_rad = (float)f.total_encoder / 65535.0f * motor->angle_max_rad * 2.0f;
    vel = (uint16_t)(((uint16_t)data[3] << 4) | (data[4] >> 4));
    torque = (uint16_t)(((uint16_t)(data[4] & 0x0fu) << 8) | data[5]);
    f.vel_radps = ((float)vel - 2047.0f) / 2048.0f * motor->omega_max_radps;
    f.torque_nm = ((float)torque - 2047.0f) / 2048.0f * motor->torque_max_nm;
    f.status = data[0] >> 4;
    f.temp_mos_c = data[6]; f.temp_rotor_c = data[7];
    f.rx_cnt++; f.last_rx_tick = now_ms;
    motor->feedback = f;
}

/** @brief 获取一致快照，不依赖 RTOS。@param motor 句柄。@param feedback 输出。 */
void DM4310_Get_Feedback(const DM4310_HandleTypeDef *motor, DM4310_Feedback_t *feedback)
{
    uint32_t primask;
    if (motor == NULL || feedback == NULL) { return; }
    primask = __get_PRIMASK();
    __disable_irq();
    *feedback = motor->feedback;
    __set_PRIMASK(primask);
}
