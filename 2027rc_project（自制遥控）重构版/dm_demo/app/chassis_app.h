#ifndef APP_CHASSIS_APP_H
#define APP_CHASSIS_APP_H

#include <stdint.h>
#include "dji_motor.h"
#include "pid.h"
#include "robot_def.h"

/* 轮序约定：[0]=LF(ID3), [1]=RF(ID2), [2]=RB(ID1), [3]=LB(ID4) */
typedef struct
{
    float wheel_radius_m;
    float chassis_radius_m;
    float target_yaw_deg;
    float current_yaw_deg;
    uint8_t heading_ready;
    uint8_t was_turning;
    uint8_t heading_wait_settle;
    uint32_t heading_settle_since_ms;
    float heading_vw_out;

    float plan_vx_pct;
    float plan_vy_pct;
    float plan_vw_pct;

    PID_T yaw_pid;
    PID_T wheel_pid[4];
    chassis_fb_t fb;
} chassis_app_t;

void chassis_app_init(chassis_app_t *app);

/* 2 ms 底盘解算 + 四轮速度环闭环（纯 C99，无队列拆任务延迟）。
 * out_can_slots[0..3] 直接对应 0x200 帧的 ID1..ID4 槽位（可直接发给 dji_motor_send_group）。
 */
void chassis_app_step(chassis_app_t *app,
                      const chassis_cmd_t *cmd,
                      const imu_data_t *imu,
                      const dji_motor_fb_t wheel_fb[4],
                      uint8_t estop,
                      uint32_t now_ms,
                      int16_t out_can_slots[4]);

#endif /* APP_CHASSIS_APP_H */
