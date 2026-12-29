#ifndef APP_GRIPPER_LIFT_APP_H
#define APP_GRIPPER_LIFT_APP_H

#include <stdint.h>
#include "dji_motor.h"
#include "pid.h"
#include "robot_def.h"

/* 保留原枚举值方便 Keil Watch 对照，末尾追加 GRIP_HOLDING=5 用于软停过渡态 */
typedef enum
{
    GRIP_OPENING = 0,
    GRIP_OPENED  = 1,
    GRIP_CLOSING = 2,
    GRIP_CLOSED  = 3,
    GRIP_FAULT   = 4,
    GRIP_HOLDING = 5
} gl_grip_state_t;

typedef enum
{
    LIFT_WAITING = 0,
    LIFT_HOMING  = 1,
    LIFT_HOMED   = 2,
    LIFT_FAULT   = 3,
    LIFT_RAISING = 4,
    LIFT_HOLDING = 5
} gl_lift_state_t;

typedef enum
{
    GRAB_IDLE      = 0,
    GRAB_LIFTING   = 1,
    GRAB_HOLDING   = 2,
    GRAB_CLAMPING  = 3,
    GRAB_RETURNING = 4,
    GRAB_FAULT     = 5
} gl_grab_state_t;

typedef struct
{
    /* 夹爪状态（ID5） */
    gl_grip_state_t grip_state;
    uint8_t grip_fault;
    uint8_t grip_feedback_seen;
    uint8_t grip_abort_active;
    gl_grip_state_t grip_abort_next;
    int16_t grip_output;
    int16_t grip_cmd_abs;
    uint32_t grip_boot_tick;
    uint32_t grip_move_tick;
    uint32_t grip_contact_tick;
    int32_t grip_contact_encoder;
    float grip_filtered_current;
    mech_speed_pid_t grip_pid;

    /* 抬升状态（ID6） */
    gl_lift_state_t lift_state;
    uint8_t lift_fault;
    uint8_t lift_home_valid;
    uint8_t lift_is_boot_homing; /* 1=上电首次回零(慢速 375), 0=按键复位下降(2.5倍速 937.5) */
    uint8_t lift_settling;
    uint8_t lift_jog_active;
    int8_t lift_jog_dir;
    int16_t lift_output;
    int32_t lift_home_encoder;
    int32_t lift_target_encoder;
    uint32_t lift_boot_tick;
    uint32_t lift_move_tick;
    uint32_t lift_contact_tick;
    uint32_t lift_settle_tick;
    int32_t lift_contact_encoder;
    float lift_filtered_current;
    mech_speed_pid_t lift_pid;

    /* 联动仲裁与动作抢占状态 */
    gl_grab_state_t grab_state;
    uint8_t last_cmd_seq;
    uint8_t pending_op;          /* 需先张开夹爪再抬升时的异步排队槽（GL_OP_BALL / GL_OP_BLOCK） */

    gripper_lift_fb_t fb;
} gripper_lift_app_t;

void gripper_lift_app_init(gripper_lift_app_t *app, uint32_t now_ms);

/* 1 ms 控制周期（纯 C99，无 HAL 依赖）：计算夹爪 ID5 与抬升 ID6 电流指令 */
void gripper_lift_app_step(gripper_lift_app_t *app,
                           uint32_t now_ms,
                           const gripper_lift_cmd_t *cmd,
                           const dji_motor_fb_t *grip_fb,
                           const dji_motor_fb_t *lift_fb,
                           uint8_t estop,
                           int16_t *out_grip_current,
                           int16_t *out_lift_current);

/* 辅助换算（导出供单测验证） */
int32_t gl_output_turns_to_counts(int32_t turns);

#endif /* APP_GRIPPER_LIFT_APP_H */
