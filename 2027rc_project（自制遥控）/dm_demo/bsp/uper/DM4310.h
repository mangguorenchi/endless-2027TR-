#ifndef DM4310_H
#define DM4310_H

#include "fdcan.h"

typedef enum
{
    eDM4310_MIT = 0x000,
    eDM4310_ANGLE_OMEGA = 0x100,
    eDM4310_OMEGA = 0x200
} DM4310_Mode_e;

typedef struct
{
    uint16_t raw_encoder;
    uint16_t pre_encoder;
    int32_t total_round;
    int32_t total_encoder;
    float pos_rad;
    float vel_radps;
    float torque_nm;
    uint8_t status;
    uint8_t temp_mos_c;
    uint8_t temp_rotor_c;
    uint8_t initialized;
    uint32_t rx_cnt;
    uint32_t last_rx_tick;
} DM4310_Feedback_t;

typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    uint16_t tx_id;
    uint8_t can_id;
    DM4310_Mode_e mode;
    float angle_max_rad;
    float omega_max_radps;
    float torque_max_nm;
    float current_max_a;
    volatile DM4310_Feedback_t feedback;
    uint32_t tx_cnt;
    uint32_t err_cnt;
} DM4310_HandleTypeDef;

/** @brief 初始化软件句柄，不发送使能或运动指令。
 * @param motor 非空句柄。
 * @param hfdcan 已由总线模块启动的 FDCAN。
 * @param can_id 电机 CAN_ID，范围 1～15。量程由应用层配置。 */
void DM4310_Init(DM4310_HandleTypeDef *motor, FDCAN_HandleTypeDef *hfdcan, uint8_t can_id);
/** @brief 更新软件模式及发送 ID；调用前应完成旧模式失能。
 * @param motor 非空句柄。
 * @param mode MIT、位置速度或速度模式。 */
void DM4310_Set_Mode(DM4310_HandleTypeDef *motor, DM4310_Mode_e mode);
/** @brief 发送当前模式使能帧。@param motor 电机句柄。@return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_Enable(DM4310_HandleTypeDef *motor);
/** @brief 发送当前模式失能帧。@param motor 电机句柄。@return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_Disable(DM4310_HandleTypeDef *motor);
/** @brief 手动清错，不自动恢复运动。@param motor 电机句柄。@return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_Clear_Error(DM4310_HandleTypeDef *motor);
/** @brief 保存当前机械位置为零点，仅允许标定时显式调用。
 * @param motor 电机句柄。@return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_Save_Zero(DM4310_HandleTypeDef *motor);
/** @brief 发送位置速度指令，有限数值按协议量程限幅。
 * @param motor 位置速度模式句柄。
 * @param pos_rad 目标位置，rad。
 * @param vel_radps 速度参数，rad/s，使用绝对值。
 * @return HAL 收发状态；非法参数返回 HAL_ERROR。 */
HAL_StatusTypeDef DM4310_AngleOmegaMode(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps);
/** @brief 发送速度指令。
 * @param motor 速度模式句柄。
 * @param vel_radps 目标速度，rad/s，有符号。
 * @return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_OmegaMode(DM4310_HandleTypeDef *motor, float vel_radps);
/** @brief 发送 MIT 指令，Kp=Kd=力矩=0 时用于自由拖动标定。
 * @param motor MIT 模式句柄。
 * @param pos_rad 目标位置，rad。
 * @param vel_radps 目标速度，rad/s。
 * @param kp 位置增益，范围 0～500。
 * @param kd 速度增益，范围 0～5。
 * @param torque_nm 前馈力矩，N·m。
 * @return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_MITMode(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps,
                               float kp, float kd, float torque_nm);
/** @brief 中断内解析反馈，允许反馈 ID 为 0 或本电机 CAN_ID。
 * @param motor 电机句柄。
 * @param header 标准数据帧头。
 * @param data 固定 8 字节；先检查 DLC 再访问。
 * @param now_ms HAL 毫秒时间戳。 */
void DM4310_Get_MotorData(DM4310_HandleTypeDef *motor, const FDCAN_RxHeaderTypeDef *header,
                         const uint8_t data[8], uint32_t now_ms);
/** @brief 在短临界区内取得一致的反馈快照。
 * @param motor 电机句柄。
 * @param feedback 输出快照。 */
void DM4310_Get_Feedback(const DM4310_HandleTypeDef *motor, DM4310_Feedback_t *feedback);

#endif
