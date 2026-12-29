#ifndef APP_ROBOT_CMD_H
#define APP_ROBOT_CMD_H

#include <stdint.h>
#include "remote_proto.h"
#include "robot_def.h"

typedef struct
{
    chassis_cmd_t chassis_cmd;
    gripper_lift_cmd_t gl_cmd;
    suction_cmd_t suction_cmd;
    robot_safety_t safety;
    uint8_t offline_timer_valid;
    uint32_t offline_since_ms;
} robot_cmd_t;

void robot_cmd_init(robot_cmd_t *cmd);

/* 5 ms 周期仲裁核心（纯 C99，可离线单测）：读取遥控数据与按键事件，产出各子系统指令并发布到 robot_bus */
void robot_cmd_step(robot_cmd_t *cmd,
                    remote_proto_t *remote,
                    uint32_t now_ms,
                    uint8_t *out_pump_on);

#endif /* APP_ROBOT_CMD_H */
