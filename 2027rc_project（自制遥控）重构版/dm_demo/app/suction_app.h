#ifndef APP_SUCTION_APP_H
#define APP_SUCTION_APP_H

#include <stdint.h>
#include "dm_motor.h"
#include "robot_def.h"

#define SUCTION_BOOT_WAIT   0u
#define SUCTION_BOOT_MOVING 1u
#define SUCTION_BOOT_DONE   2u
#define SUCTION_BOOT_FAULT  3u

typedef struct
{
    dm_motor_t motors[DM_MOTOR_NUM];

    /* 保留原 Keil Watch 标定与状态诊断字段 */
    volatile uint8_t armed;
    volatile uint8_t boot_phase;
    volatile uint8_t online[DM_MOTOR_NUM];
    volatile uint8_t fault[DM_MOTOR_NUM];
    volatile uint8_t cal_enable;
    volatile uint8_t cal_save_request;
    volatile uint8_t cal_state;
    volatile uint8_t cal_save_result;
    volatile uint8_t single_phase;

    /* 内部状态机变量 */
    float target_rad[DM_MOTOR_NUM];
    uint8_t last_axis_seq[2];
    int16_t last_motor3_step_total;
    uint8_t remote_moving[DM_MOTOR_NUM];
    uint32_t remote_move_tick[DM_MOTOR_NUM];
    uint8_t manual_started[DM_MOTOR_NUM];
    uint8_t manual_enabled[DM_MOTOR_NUM];
    uint8_t manual_captured[DM_MOTOR_NUM];

    uint8_t manual_boot_started;
    uint32_t manual_boot_tick;
    uint8_t manual_home_started[2];
    uint32_t manual_home_tick[2];
    uint8_t manual_home_done[2];
    uint8_t manual_home_settling[2];
    uint32_t manual_home_settle_tick[2];

    uint8_t cal_was_enabled;
    uint8_t cal_received_enabled;
    uint32_t cal_enable_tick;
    uint8_t single_started;
    uint8_t single_settling;
    uint32_t single_phase_tick;
    uint32_t single_settle_tick;
    dm_motor_mode_t estop_toggle_mode;

    suction_fb_t fb;
} suction_app_t;

void suction_app_init(suction_app_t *app,
                      dm_motor_tx_fn_t tx_fn,
                      void *tx_ctx,
                      daemon_t *daemons[DM_MOTOR_NUM]);

/* 10 ms 吸盘三轴状态机（纯 C99，完全可离线单测） */
void suction_app_step(suction_app_t *app,
                      uint32_t now_ms,
                      const suction_cmd_t *cmd,
                      uint8_t estop);

#endif /* APP_SUCTION_APP_H */
