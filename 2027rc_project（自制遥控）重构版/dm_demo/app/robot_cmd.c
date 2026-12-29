#include "robot_cmd.h"
#include "daemon.h"
#include "robot_bus.h"
#include "robot_crit.h"
#include <stddef.h>
#include <string.h>

void robot_cmd_init(robot_cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return;
    }
    memset(cmd, 0, sizeof(*cmd));
    cmd->safety.mode = (uint8_t)ROBOT_MODE_OFFLINE;
    cmd->chassis_cmd.speed_scale = (float)REMOTE_CHASSIS_SPEED_DEFAULT * 0.01f;
}

void robot_cmd_step(robot_cmd_t *cmd,
                    remote_proto_t *remote,
                    uint32_t now_ms,
                    uint8_t *out_pump_on)
{
    remote_data_t rdata;
    uint8_t estop;
    uint8_t online;
    uint8_t btn;
    uint32_t ev_tick;

    if (cmd == NULL || remote == NULL)
    {
        return;
    }

    remote_proto_get_data(remote, &rdata);
    robot_bus_pub_remote(&rdata);

    estop = robot_estop_is_latched();
    online = remote_proto_is_online(remote, now_ms, CHASSIS_REMOTE_TIMEOUT_MS);

    cmd->safety.estop_latched = estop;
    cmd->safety.remote_online = online;
    cmd->safety.daemon_online_mask = g_daemon_online_mask;

    if (estop != 0u)
    {
        cmd->safety.mode = (uint8_t)ROBOT_MODE_ESTOP;
        cmd->safety.pump_on = 0u;
        cmd->offline_timer_valid = 0u;

        cmd->chassis_cmd.vx_pct = 0.0f;
        cmd->chassis_cmd.vy_pct = 0.0f;
        cmd->chassis_cmd.vw_pct = 0.0f;
        cmd->chassis_cmd.speed_scale = 0.0f;
        cmd->chassis_cmd.enable = 0u;
        cmd->chassis_cmd.heading_enable = 0u;
        cmd->chassis_cmd.stamp_ms = now_ms;

        cmd->gl_cmd.jog_dir = 0;

        /* 急停态丢弃队列中所有残留按键 */
        while (remote_proto_pop_action(remote, &btn, &ev_tick) != 0u)
        {
        }
    }
    else if (online == 0u)
    {
        cmd->safety.mode = (uint8_t)ROBOT_MODE_OFFLINE;
        /* 短暂失联(< ROBOT_OFFLINE_PUMP_OFF_MS)保持气泵防偶发丢包掉件；
         * 连续失联超时则主动关闭气泵，切断气泵干扰/拉垮源并帮助通信链路脱困。 */
        if (cmd->offline_timer_valid == 0u)
        {
            cmd->offline_timer_valid = 1u;
            cmd->offline_since_ms = now_ms;
        }
        if (robot_elapsed_ms(now_ms, cmd->offline_since_ms) >= ROBOT_OFFLINE_PUMP_OFF_MS)
        {
            cmd->safety.pump_on = 0u;
        }

        cmd->chassis_cmd.vx_pct = 0.0f;
        cmd->chassis_cmd.vy_pct = 0.0f;
        cmd->chassis_cmd.vw_pct = 0.0f;
        cmd->chassis_cmd.speed_scale = 0.0f;
        cmd->chassis_cmd.enable = 0u;
        cmd->chassis_cmd.heading_enable = 0u;
        cmd->chassis_cmd.stamp_ms = now_ms;

        cmd->gl_cmd.jog_dir = 0;
    }
    else
    {
        cmd->safety.mode = (uint8_t)ROBOT_MODE_RUNNING;
        cmd->offline_timer_valid = 0u;
        cmd->safety.pump_on = (rdata.no_res_btn[0] != 0u) ? 1u : 0u;

        cmd->chassis_cmd.vx_pct = rdata.left_y * REMOTE_SIGN_FORWARD;
        cmd->chassis_cmd.vy_pct = rdata.left_x * REMOTE_SIGN_LATERAL;
        cmd->chassis_cmd.vw_pct = rdata.right_x * REMOTE_SIGN_ROTATION;
        cmd->chassis_cmd.speed_scale = (float)rdata.chassis_speed_pct * 0.01f;
        cmd->chassis_cmd.enable = 1u;
        cmd->chassis_cmd.heading_enable =
            (uint8_t)(CHASSIS_HEADING_ENABLE != 0u && rdata.chassis_speed_pct > 0u);
        cmd->chassis_cmd.stamp_ms = now_ms;

        if (rdata.lift_jog_pct >= LIFT_JOG_PERCENT_UP)
        {
            cmd->gl_cmd.jog_dir = 1;
        }
        else if (rdata.lift_jog_pct <= LIFT_JOG_PERCENT_DOWN)
        {
            cmd->gl_cmd.jog_dir = -1;
        }
        else
        {
            cmd->gl_cmd.jog_dir = 0;
        }

        while (remote_proto_pop_action(remote, &btn, &ev_tick) != 0u)
        {
            switch (btn)
            {
            case 0x04u:
                cmd->suction_cmd.axis_op[0] = (uint8_t)SUCTION_OP_HOME;
                cmd->suction_cmd.axis_seq[0]++;
                cmd->suction_cmd.axis_stamp_ms[0] = ev_tick;
                break;
            case 0x05u:
                cmd->suction_cmd.axis_op[0] = (uint8_t)SUCTION_OP_PICK;
                cmd->suction_cmd.axis_seq[0]++;
                cmd->suction_cmd.axis_stamp_ms[0] = ev_tick;
                break;
            case 0x07u:
                cmd->suction_cmd.axis_op[1] = (uint8_t)SUCTION_OP_HOME;
                cmd->suction_cmd.axis_seq[1]++;
                cmd->suction_cmd.axis_stamp_ms[1] = ev_tick;
                break;
            case 0x08u:
                cmd->suction_cmd.axis_op[1] = (uint8_t)SUCTION_OP_PICK;
                cmd->suction_cmd.axis_seq[1]++;
                cmd->suction_cmd.axis_stamp_ms[1] = ev_tick;
                break;
            case 0x09u:
                cmd->suction_cmd.motor3_step_total++;
                cmd->suction_cmd.motor3_stamp_ms = ev_tick;
                break;
            case 0x0Au:
                cmd->suction_cmd.motor3_step_total--;
                cmd->suction_cmd.motor3_stamp_ms = ev_tick;
                break;
            case 0x0Bu:
                cmd->gl_cmd.op = (uint8_t)GL_OP_BALL;
                cmd->gl_cmd.cmd_seq++;
                cmd->gl_cmd.stamp_ms = ev_tick;
                break;
            case 0x0Cu:
                cmd->gl_cmd.op = (uint8_t)GL_OP_BLOCK;
                cmd->gl_cmd.cmd_seq++;
                cmd->gl_cmd.stamp_ms = ev_tick;
                break;
            case 0x0Du:
                cmd->gl_cmd.op = (uint8_t)GL_OP_OPEN_RESET;
                cmd->gl_cmd.cmd_seq++;
                cmd->gl_cmd.stamp_ms = ev_tick;
                break;
            case 0x0Fu:
                cmd->gl_cmd.op = (uint8_t)GL_OP_CLAMP;
                cmd->gl_cmd.cmd_seq++;
                cmd->gl_cmd.stamp_ms = ev_tick;
                break;
            default:
                break;
            }
        }
    }

    robot_bus_pub_chassis_cmd(&cmd->chassis_cmd);
    robot_bus_pub_gl_cmd(&cmd->gl_cmd);
    robot_bus_pub_suction_cmd(&cmd->suction_cmd);
    robot_bus_pub_safety(&cmd->safety);

    if (out_pump_on != NULL)
    {
        *out_pump_on = cmd->safety.pump_on;
    }
}
