#include "robot_bus.h"
#include "robot_crit.h"
#include <stddef.h>
#include <string.h>

robot_bus_t g_robot_bus;
static volatile uint8_t s_estop_latched = 0u;
static volatile uint32_t s_estop_cnt = 0u;

void robot_bus_init(void)
{
    uint32_t irq = robot_irq_save();
    memset(&g_robot_bus, 0, sizeof(g_robot_bus));
    g_robot_bus.remote.chassis_speed_pct = REMOTE_CHASSIS_SPEED_DEFAULT;
    g_robot_bus.remote.lift_jog_pct = REMOTE_LIFT_JOG_MID;
    g_robot_bus.imu.yaw_deg = 180.0f;
    s_estop_latched = 0u;
    s_estop_cnt = 0u;
    robot_irq_restore(irq);
}

void robot_estop_latch(void)
{
    uint32_t irq = robot_irq_save();
    s_estop_latched = 1u;
    s_estop_cnt++;
    g_robot_bus.safety.estop_latched = 1u;
    g_robot_bus.safety.estop_cnt = s_estop_cnt;
    g_robot_bus.safety.mode = (uint8_t)ROBOT_MODE_ESTOP;
    g_robot_bus.safety.pump_on = 0u;
    robot_irq_restore(irq);
}

uint8_t robot_estop_is_latched(void)
{
    return s_estop_latched;
}

#define BUS_PUB_IMPL(fn, field, type)                  \
    void fn(const type *in)                            \
    {                                                  \
        uint32_t irq;                                  \
        if (in == NULL) { return; }                    \
        irq = robot_irq_save();                        \
        g_robot_bus.field = *in;                       \
        robot_irq_restore(irq);                        \
    }

#define BUS_SUB_IMPL(fn, field, type)                  \
    void fn(type *out)                                 \
    {                                                  \
        uint32_t irq;                                  \
        if (out == NULL) { return; }                   \
        irq = robot_irq_save();                        \
        *out = g_robot_bus.field;                      \
        robot_irq_restore(irq);                        \
    }

BUS_PUB_IMPL(robot_bus_pub_remote, remote, remote_data_t)
BUS_SUB_IMPL(robot_bus_sub_remote, remote, remote_data_t)

BUS_PUB_IMPL(robot_bus_pub_imu, imu, imu_data_t)
BUS_SUB_IMPL(robot_bus_sub_imu, imu, imu_data_t)

BUS_PUB_IMPL(robot_bus_pub_chassis_cmd, chassis_cmd, chassis_cmd_t)
BUS_SUB_IMPL(robot_bus_sub_chassis_cmd, chassis_cmd, chassis_cmd_t)

BUS_PUB_IMPL(robot_bus_pub_chassis_fb, chassis_fb, chassis_fb_t)
BUS_SUB_IMPL(robot_bus_sub_chassis_fb, chassis_fb, chassis_fb_t)

BUS_PUB_IMPL(robot_bus_pub_gl_cmd, gripper_lift_cmd, gripper_lift_cmd_t)
BUS_SUB_IMPL(robot_bus_sub_gl_cmd, gripper_lift_cmd, gripper_lift_cmd_t)

BUS_PUB_IMPL(robot_bus_pub_gl_fb, gripper_lift_fb, gripper_lift_fb_t)
BUS_SUB_IMPL(robot_bus_sub_gl_fb, gripper_lift_fb, gripper_lift_fb_t)

BUS_PUB_IMPL(robot_bus_pub_suction_cmd, suction_cmd, suction_cmd_t)
BUS_SUB_IMPL(robot_bus_sub_suction_cmd, suction_cmd, suction_cmd_t)

BUS_PUB_IMPL(robot_bus_pub_suction_fb, suction_fb, suction_fb_t)
BUS_SUB_IMPL(robot_bus_sub_suction_fb, suction_fb, suction_fb_t)

void robot_bus_pub_safety(const robot_safety_t *in)
{
    uint32_t irq;
    if (in == NULL)
    {
        return;
    }
    irq = robot_irq_save();
    g_robot_bus.safety = *in;
    if (s_estop_latched != 0u)
    {
        g_robot_bus.safety.estop_latched = 1u;
        g_robot_bus.safety.estop_cnt = s_estop_cnt;
        g_robot_bus.safety.mode = (uint8_t)ROBOT_MODE_ESTOP;
        g_robot_bus.safety.pump_on = 0u;
    }
    robot_irq_restore(irq);
}

BUS_SUB_IMPL(robot_bus_sub_safety, safety, robot_safety_t)
