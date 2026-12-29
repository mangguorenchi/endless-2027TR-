#ifndef MODULES_BUS_ROBOT_BUS_H
#define MODULES_BUS_ROBOT_BUS_H

#include "robot_def.h"

/* 静态类型化消息总线：零 malloc，Keil Watch 可直接展开 g_robot_bus 观测全车状态 */
typedef struct
{
    remote_data_t remote;
    imu_data_t imu;
    chassis_cmd_t chassis_cmd;
    chassis_fb_t chassis_fb;
    gripper_lift_cmd_t gripper_lift_cmd;
    gripper_lift_fb_t gripper_lift_fb;
    suction_cmd_t suction_cmd;
    suction_fb_t suction_fb;
    robot_safety_t safety;
} robot_bus_t;

extern robot_bus_t g_robot_bus;

void robot_bus_init(void);

/* 原子急停锁存入口（可在中断或任意任务读取，仅上电/复位清除） */
void robot_estop_latch(void);
uint8_t robot_estop_is_latched(void);

void robot_bus_pub_remote(const remote_data_t *in);
void robot_bus_sub_remote(remote_data_t *out);

void robot_bus_pub_imu(const imu_data_t *in);
void robot_bus_sub_imu(imu_data_t *out);

void robot_bus_pub_chassis_cmd(const chassis_cmd_t *in);
void robot_bus_sub_chassis_cmd(chassis_cmd_t *out);

void robot_bus_pub_chassis_fb(const chassis_fb_t *in);
void robot_bus_sub_chassis_fb(chassis_fb_t *out);

void robot_bus_pub_gl_cmd(const gripper_lift_cmd_t *in);
void robot_bus_sub_gl_cmd(gripper_lift_cmd_t *out);

void robot_bus_pub_gl_fb(const gripper_lift_fb_t *in);
void robot_bus_sub_gl_fb(gripper_lift_fb_t *out);

void robot_bus_pub_suction_cmd(const suction_cmd_t *in);
void robot_bus_sub_suction_cmd(suction_cmd_t *out);

void robot_bus_pub_suction_fb(const suction_fb_t *in);
void robot_bus_sub_suction_fb(suction_fb_t *out);

void robot_bus_pub_safety(const robot_safety_t *in);
void robot_bus_sub_safety(robot_safety_t *out);

#endif /* MODULES_BUS_ROBOT_BUS_H */
