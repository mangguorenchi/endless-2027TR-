#ifndef APP_GRIPPER_H
#define APP_GRIPPER_H

#include <stdint.h>

/* 状态数值保留队友约定，方便 Keil Watch 观察。 */
typedef enum eGripperState
{
    GRIP_OPENING = 0,
    GRIP_OPENED  = 1,
    GRIP_CLOSING = 2,
    GRIP_CLOSED   = 3,
    GRIP_FAULT   = 4
} Gripper_State_t;

typedef struct
{
    int16_t rpm;           /* 转子转速，rpm */
    int16_t current;       /* 带方向电流，C620 原始计数 */
    int32_t encoder;       /* 跨圈累计编码器计数 */
    uint32_t last_tick;    /* 最近反馈时间，ms */
    uint32_t frames;       /* 有效反馈累计帧数，0 表示尚未上线 */
} Gripper_Feedback_t;

extern volatile Gripper_State_t gripper_state;
/* 故障：1 首次反馈超时；2 反馈中断；3 张开超时；4 空反馈；5 抬升联动故障。 */
extern volatile uint8_t gripper_fault;
extern volatile uint8_t grip_request;
extern volatile int16_t gripper_current_command;
extern volatile int16_t gripper_output;

typedef enum
{
    LIFT_WAITING = 0,
    LIFT_HOMING = 1,
    LIFT_HOMED = 2,
    LIFT_FAULT = 3,
    LIFT_RAISING = 4,
    LIFT_HOLDING = 5
} Lift_State_t;
extern volatile Lift_State_t lift_state;
/* 1 首次反馈超时，2 反馈中断，3 复位超时，4 空反馈，5 方向未配置，7 夹爪联动故障。 */
extern volatile uint8_t lift_fault;
extern volatile int16_t lift_output;
extern volatile int32_t lift_target_encoder;
typedef enum
{
    GRAB_IDLE = 0,
    GRAB_LIFTING = 1,
    GRAB_HOLDING = 2,
    GRAB_CLAMPING = 3,
    GRAB_RETURNING = 4,
    GRAB_FAULT = 5
} Grab_State_t;
extern volatile Grab_State_t grab_state;
void Gripper_RequestBall(void);
/** @brief 同一 1 ms 周期内执行夹爪/抬升及联动顺序，合发 ID5/6 电流。 */
void GripperLift_Update(uint32_t now, const Gripper_Feedback_t *grip, const Gripper_Feedback_t *lift);
void Lift_OnFeedback(uint16_t angle, int16_t rpm, int16_t current, uint32_t now);
void Lift_ReadFeedback(Gripper_Feedback_t *feedback);
int16_t Lift_Update(uint32_t now, const Gripper_Feedback_t *feedback);
/** @brief 串口屏滑块点动请求，每个控制周期调用一次。
 * @param direction -1 向下点动，0 停止并保持实际位置，+1 向上点动。
 * @note 归零后可微调预设高度或夹紧后的高度；下降复位和故障期间不响应点动。 */
void Lift_JogSet(int8_t direction);

/** @brief 初始化为零输出；首次有效反馈到达后执行自动张开。
 * @param now 当前时间，ms。 @note 在启用夹爪接收中断和任务之前调用。 */
void Gripper_Init(uint32_t now);
/** @brief 夹爪独立控制任务，固定周期读取反馈、计算并发送电流。
 * @param argument 保留参数，未使用。 @note 栈余量与调度抖动尚待实机验证。 */
void Gripper_Task(void *argument);
/** @brief 夹块：底部以上输出轴 2 转，持续位置控制，不自动夹紧。 */
void Gripper_RequestClose(void);
/** @brief 0F 只夹紧，保持抬升当前目标和运动状态；不清除故障。 */
void Gripper_RequestClamp(void);
/** @brief 张开夹爪并下降触底，取消等待中的夹取；不清除锁存故障。 */
void Gripper_RequestOpen(void);
/** @brief 更新用户按键消抖状态，稳定松开后的一次按下触发夹紧。
 * @param now 当前时间，ms。 @param pressed 1 为按下，0 为松开。
 * @note 每个控制周期调用；上电按住和持续长按均不会反复触发。 */
void Gripper_KeyUpdate(uint32_t now, uint8_t pressed);
/** @brief 接收回调更新反馈，处理 8192 计数编码器的跨圈差值。
 * @param angle 单圈角度计数，0～8191。 @param rpm 转子转速，rpm。
 * @param current 带方向电流，C620 原始计数。 @param now 接收时间，ms。 */
void Gripper_OnFeedback(uint16_t angle, int16_t rpm, int16_t current, uint32_t now);
/** @brief 在短临界区中获取完整反馈快照，避免中断更新导致字段不一致。
 * @param feedback 输出地址，为空时不执行。 */
void Gripper_ReadFeedback(Gripper_Feedback_t *feedback);
/** @brief 执行一轮夹爪状态机、速度 PID 和电流斜坡。
 * @param now 当前时间，ms。 @param f 同一时刻的反馈快照。
 * @return 带方向电流，原始计数；故障或待机返回 0。
 * @note 必须每 1 ms 调用；夹紧持续保持，可由张开指令解除。 */
int16_t Gripper_Update(uint32_t now, const Gripper_Feedback_t *f);

#endif
