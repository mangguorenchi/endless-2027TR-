#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include <stdint.h>
#include "robot_config.h"

/* ============================================================================
 * 全车跨层数据结构与枚举定义（静态消息总线与 App 层共用，纯 C99 无 HAL 依赖）
 * ============================================================================ */

typedef enum
{
    ROBOT_MODE_OFFLINE = 0,
    ROBOT_MODE_RUNNING = 1,
    ROBOT_MODE_ESTOP   = 2
} robot_mode_t;

typedef struct
{
    float left_x;                /* -100..+100 (已做死区平滑) */
    float left_y;                /* -100..+100 */
    float right_x;               /* -100..+100 */
    float right_y;               /* -100..+100 */
    uint8_t chassis_speed_pct;   /* 0..100 */
    uint8_t lift_jog_pct;        /* 0..100 */
    uint8_t no_res_btn[4];       /* 保持按键 bit4..7，[0]=气泵 */
    uint8_t other_data[3];       /* 帧 [11..13] */
    uint8_t valid;               /* 是否收到过合法帧 */
    uint32_t last_rx_ms;         /* 最近有效帧时间戳 */
    uint32_t rx_ok_cnt;          /* 有效帧累计 */
    uint32_t rx_err_cnt;         /* CRC/帧尾错误累计 */
} remote_data_t;

typedef struct
{
    float yaw_deg;               /* 连续累计航向（上电从 180° 起算） */
    float gyro_z_dps;            /* Z 轴角速度（deg/s，与 yaw_deg 变化率同号，用于锁头阻尼与停稳判定） */
    float roll_deg;
    float pitch_deg;
    uint8_t valid;
    uint32_t last_tick_ms;
    uint32_t ok_cnt;
} imu_data_t;

typedef struct
{
    float vx_pct;                /* -100..+100，前后 */
    float vy_pct;                /* -100..+100，左右 */
    float vw_pct;                /* -100..+100，旋转 */
    float speed_scale;           /* 0.0..1.0 */
    uint8_t enable;              /* 1=允许运动，0=归零停止 */
    uint8_t heading_enable;      /* 1=允许航向锁头 */
    uint32_t stamp_ms;
} chassis_cmd_t;

typedef struct
{
    float wheel_target_rpm[4];   /* [LF, RF, RB, LB] */
    int16_t wheel_actual_rpm[4];
    int16_t wheel_current[4];
    uint8_t wheel_online_mask;   /* bit0..3 对应 LF/RF/RB/LB */
    uint8_t heading_locked;
} chassis_fb_t;

typedef enum
{
    GL_OP_NONE       = 0,
    GL_OP_BLOCK      = 1,        /* 0x0C 夹块：抬升 2 圈 */
    GL_OP_OPEN_RESET = 2,        /* 0x0D 张开并复位下降 */
    GL_OP_BALL       = 3,        /* 0x0B 夹球：抬升 5 圈减转子 4 圈 */
    GL_OP_CLAMP      = 4         /* 0x0F 夹紧 */
} gripper_lift_op_t;

typedef struct
{
    uint8_t op;                  /* gripper_lift_op_t */
    uint8_t cmd_seq;             /* 每次新按键递增，用于去重与抢占识别 */
    int8_t jog_dir;              /* -1 向下, 0 保持, +1 向上 */
    uint32_t stamp_ms;
} gripper_lift_cmd_t;

typedef struct
{
    uint8_t gripper_state;
    uint8_t gripper_fault;
    uint8_t lift_state;
    uint8_t lift_fault;
    uint8_t grab_state;
    uint8_t lift_home_valid;
    int16_t gripper_output;
    int16_t lift_output;
    int32_t lift_target_encoder;
} gripper_lift_fb_t;

typedef enum
{
    SUCTION_OP_NONE = 0,
    SUCTION_OP_HOME = 1,         /* 0x04(轴0) / 0x07(轴1) 回零 */
    SUCTION_OP_PICK = 2          /* 0x05(轴0) / 0x08(轴1) 去取块位 */
} suction_op_t;

typedef struct
{
    uint8_t axis_op[2];          /* 轴 0/1 最新目标操作 */
    uint8_t axis_seq[2];         /* 轴 0/1 命令序号 */
    uint32_t axis_stamp_ms[2];
    int16_t motor3_step_total;   /* 轴 2(ID3) 累计相对步数（消费端按差值取） */
    uint32_t motor3_stamp_ms;
} suction_cmd_t;

typedef struct
{
    uint8_t armed;
    uint8_t boot_phase;
    uint8_t online[DM_MOTOR_NUM];
    uint8_t fault[DM_MOTOR_NUM];
    float pos_rad[DM_MOTOR_NUM];
} suction_fb_t;

typedef struct
{
    uint8_t mode;                /* robot_mode_t */
    uint8_t estop_latched;       /* 1=永久急停锁存 */
    uint8_t remote_online;       /* 1=遥控在线 */
    uint8_t pump_on;             /* 1=气泵开 */
    uint32_t estop_cnt;          /* 急停触发计数 */
    uint32_t daemon_online_mask; /* 所有注册模块在线位图 */
} robot_safety_t;

#endif /* ROBOT_DEF_H */
