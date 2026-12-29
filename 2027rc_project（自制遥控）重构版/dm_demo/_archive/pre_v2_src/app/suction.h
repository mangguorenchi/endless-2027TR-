#ifndef SUCTION_H
#define SUCTION_H

#include "DM4310.h"
#include "config.h"

typedef enum
{
    eSuction_Fault_None = 0,
    eSuction_Fault_Motor = 1,
    eSuction_Fault_NoFeedback = 2,
    eSuction_Fault_NotEnabled = 3,
    eSuction_Fault_MoveTimeout = 4
} Suction_Fault_Reason_e;

typedef struct
{
    Suction_Fault_Reason_e reason;
    uint8_t status;
    uint32_t elapsed_ms; /* 本次使能尝试耗时，ms；电机自报故障时为 0 */
    uint32_t tick_ms;    /* HAL 时间，ms */
    uint32_t rx_cnt;
    uint32_t tx_cnt;
    uint32_t tx_err_cnt;
} Suction_Fault_Record_t;

extern volatile Suction_Fault_Record_t suction_first_fault[DM_MOTOR_NUM];
extern DM4310_HandleTypeDef dm4310_motor[DM_MOTOR_NUM];
extern volatile uint8_t suction_active;  /* 1=正在执行上/下档目标 */
extern volatile uint8_t suction_stage;   /* 0：中位待命；1：伸出档；2：收回档 */
extern volatile uint8_t suction_fault[DM_MOTOR_NUM]; /* 1：故障锁定，回中清除 */
extern volatile uint8_t suction_online[DM_MOTOR_NUM];
extern volatile uint8_t suction_armed;   /* 1=1、2 号上电归零均稳定完成，允许接收遥控动作 */
extern volatile uint8_t suction_boot_phase; /* 0=等待 1=自举中 2=成功 3=失败锁定，复位重试 */

/* 仅标定模式使用；上电为 0。托住机构、核对量程后在 Watch 写 1 开启零力矩，写 0 失能。 */
extern volatile uint8_t suction_cal_enable;
/* 先令 enable=0，等待 state=0 后写 1，任务消费一次；禁止连续写入。 */
extern volatile uint8_t suction_cal_save_request;
extern volatile uint8_t suction_cal_state; /* 当前选中电机：0 失能反馈在线，1 等待反馈/使能，2 零力矩，3 故障 */
extern volatile uint8_t suction_cal_save_result; /* 0 未执行，1 已提交未验证，2 条件不满足，3 发送失败 */
extern volatile uint8_t suction_single_phase; /* 单轴/双轴自动共用：0 等待，1 使能，2 去目标，3 停留，4 电机 1 回零，5 完成保持，6 故障失能 */

/** @brief 初始化三台达妙电机，使用 FDCAN2，保持失能。 */
void Suction_Init(void);
/** @brief 提交已通过 CRC 校验的遥控一次性动作，不阻塞，可从中断调用。
 * @param action 04/05：1 号回零/配置取块目标；07/08：2 号回零/配置取块目标；09/0A：3 号目标加/减 1.5 rad。
 * @return 无。@note 1、2 号归零完成且对应电机使能后接收；故障拒绝请求，3 号目标超量程拒绝增量。 */
void Suction_RequestRemoteAction(uint8_t action);
/** @brief 周期 10 ms 的吸盘任务；默认遥控触发，上电使能并保持当前位置，标定关闭。
 * @param argument 未使用。
 * @note 上电 1 号等待 3 秒、2 号等待 6 秒后分别使能归零，两轴均到位稳定 200 ms 才接收遥控。
 *       随后 3 号使能保持当前位置，接收 09/0A 相对动作；使能确认无限等待。
 *       断电或故障失能不提供保持力。 */
void Suction_Task(void *argument);

#endif
