#ifndef MODULES_MOTOR_ODRIVE_MOTOR_H
#define MODULES_MOTOR_ODRIVE_MOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "daemon.h"
#include "robot_def.h"

/* ODrive v0.5.1 CANSimple 标准帧命令 ID（StdId = (node_id << 5) | cmd_id） */
#define ODRIVE_CMD_HEARTBEAT         0x01u
#define ODRIVE_CMD_ESTOP             0x02u
#define ODRIVE_CMD_SET_AXIS_STATE    0x07u
#define ODRIVE_CMD_GET_ENCODER_EST   0x09u
#define ODRIVE_CMD_SET_INPUT_VEL     0x0Du
#define ODRIVE_CMD_CLEAR_ERRORS      0x18u

/* ODrive v0.5.1 轴运行状态枚举值 */
#define ODRIVE_STATE_UNDEFINED          0u
#define ODRIVE_STATE_IDLE               1u
#define ODRIVE_STATE_SENSORLESS_CONTROL 5u
#define ODRIVE_STATE_CLOSED_LOOP        8u

/* 周期限流常量：避免 2ms 控制任务刷爆 CAN 或反复重触发无感斜坡 */
#define ODRIVE_VEL_TX_PERIOD_MS      10u
#define ODRIVE_STATE_TX_PERIOD_MS    200u
#define ODRIVE_IDLE_RETRY_PERIOD_MS  100u

typedef uint8_t (*odrive_motor_tx_fn_t)(bsp_can_bus_t bus,
                                        uint16_t std_id,
                                        const uint8_t *data,
                                        uint8_t len,
                                        void *tx_ctx);

typedef struct
{
    uint32_t axis_error;     /* ODrive 心跳上报的轴错误码（0 表示无错） */
    uint8_t current_state;   /* ODrive 当前轴状态（1=IDLE, 5=无感, 8=闭环） */
    float pos_turns;         /* 编码器估计位置，单位 turns（0x09 帧更新） */
    float vel_turns_s;       /* 编码器估计转速，单位 turns/s（0x09 帧更新） */
    uint32_t hb_cnt;         /* 已收到的心跳帧计数 */
    uint32_t enc_cnt;        /* 已收到的编码器反馈帧计数 */
    uint32_t last_hb_ms;     /* 最近一次心跳到达时刻，ms */
    uint32_t last_enc_ms;    /* 最近一次编码器帧到达时刻，ms */
} odrive_motor_fb_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint8_t node_id;         /* 0..63 */
    float max_vel_turns_s;   /* 发送转速限幅上限，turns/s */
    odrive_motor_fb_t fb;
    volatile uint32_t tx_cnt;
    volatile uint32_t err_cnt;
    odrive_motor_tx_fn_t tx_fn;
    void *tx_ctx;
    daemon_t *daemon;
} odrive_motor_t;

/* 单轮左摇杆测试控制器（兼容无感状态 5 与有感闭环状态 8） */
typedef struct
{
    uint8_t run_state;           /* 目标运行状态：5=无感，8=有感闭环 */
    float min_vel_turns_s;       /* 无感模式最低运行转速，turns/s */
    float max_vel_turns_s;       /* 最大目标转速，turns/s */
    float stick_deadband_pct;    /* 摇杆启停门限，%（例如 10%） */
    uint32_t hb_timeout_ms;      /* 心跳离线判定超时，ms */

    /* 运行时可观测状态（供 Keil Watch 查看） */
    uint8_t online;              /* 1=收到心跳且未超时 */
    uint8_t active;              /* 1=当前正在驱动运行，0=处于待机停机 */
    uint8_t fault;               /* 1=ODrive 心跳报错（axis_error != 0） */
    float target_vel_turns_s;    /* 当前下发目标转速，turns/s */
    uint32_t last_vel_tx_ms;
    uint32_t last_state_tx_ms;
    uint8_t vel_tx_valid;
    uint8_t state_tx_valid;
} odrive_single_ctrl_t;

void odrive_motor_init(odrive_motor_t *m,
                       bsp_can_bus_t bus,
                       uint8_t node_id,
                       float max_vel_turns_s,
                       odrive_motor_tx_fn_t tx_fn,
                       void *tx_ctx,
                       daemon_t *daemon);

void odrive_motor_on_rx(const bsp_can_rx_frame_t *frame, void *ctx);
void odrive_motor_read_fb(const odrive_motor_t *m, odrive_motor_fb_t *out);

uint8_t odrive_motor_set_state(odrive_motor_t *m, uint32_t state);
uint8_t odrive_motor_set_vel(odrive_motor_t *m, float vel_turns_s, float torque_ff);
uint8_t odrive_motor_clear_errors(odrive_motor_t *m);

void odrive_single_ctrl_init(odrive_single_ctrl_t *ctrl,
                             uint8_t run_state,
                             float min_vel_turns_s,
                             float max_vel_turns_s,
                             float stick_deadband_pct,
                             uint32_t hb_timeout_ms);

void odrive_single_ctrl_step(odrive_single_ctrl_t *ctrl,
                             odrive_motor_t *m,
                             const chassis_cmd_t *cmd,
                             uint8_t estop,
                             uint32_t now_ms);

#endif /* MODULES_MOTOR_ODRIVE_MOTOR_H */
