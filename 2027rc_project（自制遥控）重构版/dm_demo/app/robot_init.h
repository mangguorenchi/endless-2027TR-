#ifndef APP_ROBOT_INIT_H
#define APP_ROBOT_INIT_H

#include <stdint.h>
#include "chassis_app.h"
#include "dji_motor.h"
#include "gripper_lift_app.h"
#include "odrive_motor.h"
#include "remote_proto.h"
#include "robot_cmd.h"
#include "suction_app.h"

/* 暴露全局核心句柄，方便 Keil Watch 实时观测全车各层状态 */
extern remote_proto_t g_remote_proto;
extern dji_motor_t g_wheel_motors[4];
extern dji_motor_t g_grip_motor;
extern dji_motor_t g_lift_motor;
extern odrive_motor_t g_odrive_motor;
extern odrive_single_ctrl_t g_odrive_ctrl;
extern robot_cmd_t g_robot_cmd;
extern chassis_app_t g_chassis_app;
extern gripper_lift_app_t g_gl_app;
extern suction_app_t g_suction_app;

/* 各 RTOS 任务剩余最小栈字数（高水位监控）：[0]=GripperLift [1]=Chassis [2]=RobotCmd [3]=Suction [4]=Imu */
extern volatile uint32_t g_robot_stack_free_words[5];

/* 在 main() 外设初始化完成、调度器启动前调用 */
void Robot_Init(void);

/* 在 MX_FREERTOS_Init() 内创建 5 个标准 RTOS 任务 */
void Robot_CreateTasks(void);

#endif /* APP_ROBOT_INIT_H */
