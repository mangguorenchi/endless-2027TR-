#include "suction_app.h"
#include "robot_config.h"
#include "robot_crit.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static uint8_t suction_fb_online(const dm_motor_fb_t *fb, uint32_t now_ms)
{
    return (uint8_t)(fb != NULL && fb->initialized != 0u &&
                     robot_elapsed_ms(now_ms, fb->last_rx_tick) <= DM_RX_TIMEOUT_MS);
}

static void suction_single_transition(suction_app_t *app, uint8_t phase, uint32_t now_ms)
{
    app->single_phase = phase;
    app->single_phase_tick = now_ms;
    app->single_settling = 0u;
}

static uint8_t suction_single_settled(suction_app_t *app, float pos_rad, float goal_rad, uint32_t now_ms)
{
    if (!isfinite(pos_rad) || fabsf(pos_rad - goal_rad) > SUCTION_SINGLE_TOL_RAD)
    {
        app->single_settling = 0u;
        return 0u;
    }
    if (app->single_settling == 0u)
    {
        app->single_settling = 1u;
        app->single_settle_tick = now_ms;
    }
    return (uint8_t)(robot_elapsed_ms(now_ms, app->single_settle_tick) >= SUCTION_SINGLE_SETTLE_MS);
}

static void suction_calibration_step(suction_app_t *app, uint32_t now_ms)
{
    dm_motor_t *m = &app->motors[SUCTION_CAL_MOTOR_INDEX];
    dm_motor_fb_t fb;
    uint8_t i;

    for (i = 0u; i < DM_MOTOR_NUM; i++)
    {
        if (i != SUCTION_CAL_MOTOR_INDEX)
        {
            (void)dm_motor_disable(&app->motors[i]);
        }
    }
    dm_motor_read_fb(m, &fb);
    app->online[SUCTION_CAL_MOTOR_INDEX] = suction_fb_online(&fb, now_ms);

    if (app->cal_enable == 0u)
    {
        app->cal_was_enabled = 0u;
        app->cal_received_enabled = 0u;
        app->cal_state = (app->online[SUCTION_CAL_MOTOR_INDEX] != 0u && fb.status == 0u) ? 0u : 1u;
        if (app->cal_save_request == 0u || app->cal_state != 0u)
        {
            dm_motor_set_mode(m, DM_MODE_ANGLE_OMEGA);
            (void)dm_motor_disable(m);
            dm_motor_set_mode(m, DM_MODE_MIT);
            (void)dm_motor_disable(m);
        }
    }
    else
    {
        if (app->cal_was_enabled == 0u)
        {
            app->cal_was_enabled = 1u;
            app->cal_enable_tick = now_ms;
        }
        if ((app->online[SUCTION_CAL_MOTOR_INDEX] != 0u && fb.status > 1u) ||
            (app->cal_received_enabled != 0u && (app->online[SUCTION_CAL_MOTOR_INDEX] == 0u || fb.status != 1u)) ||
            (app->cal_received_enabled == 0u && robot_elapsed_ms(now_ms, app->cal_enable_tick) > DM_ENABLE_TIMEOUT_MS))
        {
            app->cal_enable = 0u;
            app->cal_state = 3u;
            (void)dm_motor_disable(m);
        }
        else if (app->online[SUCTION_CAL_MOTOR_INDEX] != 0u && fb.status == 1u)
        {
            app->cal_received_enabled = 1u;
            app->cal_state = 2u;
            (void)dm_motor_send_mit(m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
        else
        {
            app->cal_state = 1u;
            if (dm_motor_send_mit(m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f) != 0u)
            {
                (void)dm_motor_enable(m);
            }
        }
    }

    if (app->cal_save_request != 0u)
    {
        app->cal_save_request = 0u;
        if (app->cal_enable != 0u || app->cal_state != 0u || fb.status != 0u)
        {
            app->cal_save_result = 2u;
        }
        else
        {
            app->cal_save_result = (dm_motor_save_zero(m) != 0u) ? 1u : 3u;
        }
    }
}

static void suction_single_auto_step(suction_app_t *app, uint32_t now_ms)
{
    dm_motor_t *m = &app->motors[SUCTION_CAL_MOTOR_INDEX];
    dm_motor_fb_t fb;
    uint8_t i;

    for (i = 0u; i < DM_MOTOR_NUM; i++)
    {
        if (i != SUCTION_CAL_MOTOR_INDEX)
        {
            (void)dm_motor_disable(&app->motors[i]);
        }
    }
    if (app->single_started == 0u)
    {
        app->single_started = 1u;
        app->single_phase_tick = now_ms;
    }
    dm_motor_read_fb(m, &fb);
    app->online[SUCTION_CAL_MOTOR_INDEX] = suction_fb_online(&fb, now_ms);

    if (app->single_phase == 0u)
    {
        (void)dm_motor_disable(m);
        if (robot_elapsed_ms(now_ms, app->single_phase_tick) >= SUCTION_SINGLE_WAIT_MS)
        {
            suction_single_transition(app, 1u, now_ms);
        }
        return;
    }
    if (app->single_phase == 1u)
    {
        if (app->online[SUCTION_CAL_MOTOR_INDEX] != 0u && fb.status == 1u)
        {
            suction_single_transition(app, 2u, now_ms);
        }
        else if (app->online[SUCTION_CAL_MOTOR_INDEX] != 0u && fb.status > 1u)
        {
            suction_single_transition(app, 6u, now_ms);
        }
        else if (app->online[SUCTION_CAL_MOTOR_INDEX] != 0u)
        {
            if (dm_motor_send_angle_omega(m, fb.pos_rad, SUCTION_SINGLE_SPEED_RADPS) == 0u ||
                dm_motor_enable(m) == 0u)
            {
                suction_single_transition(app, 6u, now_ms);
                (void)dm_motor_disable(m);
            }
            return;
        }
        else
        {
            return;
        }
    }
    if (app->single_phase >= 2u && app->single_phase <= 5u)
    {
        float goal = (app->single_phase <= 3u) ? SUCTION_SINGLE_TARGET_RAD : SUCTION_SINGLE_HOME_RAD;
        if (app->online[SUCTION_CAL_MOTOR_INDEX] == 0u || fb.status != 1u)
        {
            suction_single_transition(app, 6u, now_ms);
        }
        else
        {
            if ((app->single_phase == 2u || app->single_phase == 4u) &&
                robot_elapsed_ms(now_ms, app->single_phase_tick) > SUCTION_SINGLE_TIMEOUT_MS)
            {
                suction_single_transition(app, 6u, now_ms);
            }
            else
            {
                if (app->single_phase == 2u && suction_single_settled(app, fb.pos_rad, goal, now_ms) != 0u)
                {
                    suction_single_transition(app, 3u, now_ms);
                }
                else if (app->single_phase == 3u &&
                         robot_elapsed_ms(now_ms, app->single_phase_tick) >= SUCTION_SINGLE_HOLD_MS)
                {
                    suction_single_transition(app, 4u, now_ms);
                    goal = SUCTION_SINGLE_HOME_RAD;
                }
                else if (app->single_phase == 4u && suction_single_settled(app, fb.pos_rad, goal, now_ms) != 0u)
                {
                    suction_single_transition(app, 5u, now_ms);
                }
                if (dm_motor_send_angle_omega(m, goal, SUCTION_SINGLE_SPEED_RADPS) == 0u)
                {
                    suction_single_transition(app, 6u, now_ms);
                }
            }
        }
    }
    if (app->single_phase == 6u)
    {
        (void)dm_motor_disable(m);
    }
}

static void suction_manual_axis_step(suction_app_t *app,
                                     uint8_t idx,
                                     uint32_t now_ms,
                                     const suction_cmd_t *cmd)
{
    dm_motor_t *m = &app->motors[idx];
    dm_motor_fb_t fb;
    uint8_t req_op = (uint8_t)SUCTION_OP_NONE;
    uint32_t req_stamp = 0u;
    int16_t step_delta = 0;

    dm_motor_read_fb(m, &fb);
    app->online[idx] = suction_fb_online(&fb, now_ms);

    if (app->manual_started[idx] == 0u)
    {
        app->manual_started[idx] = 1u;
    }
    if (app->manual_captured[idx] == 0u && app->online[idx] != 0u &&
        fb.status <= 1u && isfinite(fb.pos_rad))
    {
        app->target_rad[idx] = fb.pos_rad;
        app->manual_captured[idx] = 1u;
    }

    /* 仅在 1/2 号归零完成(armed=1)且本轴已使能无故障时消费遥控指令；其余时刻丢弃陈旧序号 */
    if (cmd != NULL)
    {
        uint8_t can_accept = (uint8_t)(app->armed != 0u && app->manual_enabled[idx] != 0u && app->fault[idx] == 0u);
        if (idx < 2u)
        {
            if (cmd->axis_seq[idx] != app->last_axis_seq[idx])
            {
                app->last_axis_seq[idx] = cmd->axis_seq[idx];
                if (can_accept != 0u)
                {
                    req_op = cmd->axis_op[idx];
                    req_stamp = cmd->axis_stamp_ms[idx];
                }
            }
        }
        else
        {
            int16_t diff = (int16_t)(cmd->motor3_step_total - app->last_motor3_step_total);
            app->last_motor3_step_total = cmd->motor3_step_total;
            if (can_accept != 0u && diff != 0)
            {
                if (diff > 16) { diff = 16; }
                if (diff < -16) { diff = -16; }
                step_delta = diff;
                req_stamp = cmd->motor3_stamp_ms;
            }
        }
    }

    /* 新目标立即覆盖并重置计时器（软抢占，连续插队绝不误撞 15s 超时） */
    if (idx < 2u && req_op != (uint8_t)SUCTION_OP_NONE &&
        robot_elapsed_ms(now_ms, req_stamp) <= CHASSIS_REMOTE_TIMEOUT_MS && app->fault[idx] == 0u)
    {
        float goal = (req_op == (uint8_t)SUCTION_OP_HOME)
                         ? SUCTION_SINGLE_HOME_RAD
                         : ((idx == 0u) ? SUCTION_PICK_MOTOR1_RAD : SUCTION_PICK_MOTOR2_RAD);
        app->target_rad[idx] = goal;
        app->remote_moving[idx] = 1u;
        app->remote_move_tick[idx] = now_ms;
    }
    if (idx == 2u && step_delta != 0 &&
        robot_elapsed_ms(now_ms, req_stamp) <= CHASSIS_REMOTE_TIMEOUT_MS && app->fault[idx] == 0u)
    {
        float goal = app->target_rad[2] + (float)step_delta * SUCTION_MOTOR3_STEP_RAD;
        if (isfinite(goal) && fabsf(goal) <= m->angle_max_rad)
        {
            app->target_rad[2] = goal;
            app->remote_moving[2] = 1u;
            app->remote_move_tick[2] = now_ms;
        }
    }

    if (app->manual_started[idx] == 0u || app->fault[idx] != 0u)
    {
        (void)dm_motor_disable(m);
        return;
    }

    if ((app->online[idx] != 0u && (fb.status > 1u || !isfinite(fb.pos_rad))) ||
        (app->manual_enabled[idx] != 0u && (app->online[idx] == 0u || fb.status != 1u)))
    {
        app->fault[idx] = 1u;
    }
    else if (app->online[idx] != 0u && fb.status == 1u)
    {
        if (app->manual_enabled[idx] == 0u)
        {
            app->remote_move_tick[idx] = now_ms;
        }
        app->manual_enabled[idx] = 1u;
        if (fabsf(fb.pos_rad - app->target_rad[idx]) <= SUCTION_SINGLE_TOL_RAD)
        {
            app->remote_moving[idx] = 0u;
        }
        if ((app->remote_moving[idx] != 0u &&
             robot_elapsed_ms(now_ms, app->remote_move_tick[idx]) > SUCTION_SINGLE_TIMEOUT_MS) ||
            dm_motor_send_angle_omega(m, app->target_rad[idx], SUCTION_SINGLE_SPEED_RADPS) == 0u)
        {
            app->fault[idx] = 1u;
        }
    }
    else if (app->online[idx] != 0u)
    {
        if (dm_motor_send_angle_omega(m, app->target_rad[idx], SUCTION_SINGLE_SPEED_RADPS) == 0u ||
            dm_motor_enable(m) == 0u)
        {
            app->fault[idx] = 1u;
        }
    }

    if (app->fault[idx] != 0u)
    {
        (void)dm_motor_disable(m);
    }
}

static void suction_manual_step(suction_app_t *app, uint32_t now_ms, const suction_cmd_t *cmd)
{
    uint8_t i;

    if (app->manual_boot_started == 0u)
    {
        app->manual_boot_started = 1u;
        app->manual_boot_tick = now_ms;
    }
    if (robot_elapsed_ms(now_ms, app->manual_boot_tick) < SUCTION_SINGLE_WAIT_MS)
    {
        if (cmd != NULL)
        {
            app->last_axis_seq[0] = cmd->axis_seq[0];
            app->last_axis_seq[1] = cmd->axis_seq[1];
            app->last_motor3_step_total = cmd->motor3_step_total;
        }
        for (i = 0u; i < DM_MOTOR_NUM; i++)
        {
            (void)dm_motor_disable(&app->motors[i]);
        }
        return;
    }

    if (app->boot_phase == SUCTION_BOOT_WAIT)
    {
        app->boot_phase = SUCTION_BOOT_MOVING;
    }

    for (i = 0u; i < 2u; i++)
    {
        if (i == 1u && robot_elapsed_ms(now_ms, app->manual_boot_tick) < SUCTION_MOTOR2_BOOT_WAIT_MS)
        {
            if (cmd != NULL)
            {
                app->last_axis_seq[1] = cmd->axis_seq[1];
            }
            (void)dm_motor_disable(&app->motors[1]);
            continue;
        }

        suction_manual_axis_step(app, i, now_ms, cmd);
        if (app->fault[i] == 0u && app->manual_enabled[i] != 0u && app->manual_home_done[i] == 0u)
        {
            dm_motor_fb_t fb;
            dm_motor_read_fb(&app->motors[i], &fb);
            if (app->manual_home_started[i] == 0u)
            {
                app->manual_home_started[i] = 1u;
                app->manual_home_tick[i] = now_ms;
                app->target_rad[i] = SUCTION_SINGLE_HOME_RAD;
                app->remote_moving[i] = 1u;
                app->remote_move_tick[i] = now_ms;
            }
            if (fabsf(fb.pos_rad - SUCTION_SINGLE_HOME_RAD) <= SUCTION_SINGLE_TOL_RAD)
            {
                if (app->manual_home_settling[i] == 0u)
                {
                    app->manual_home_settling[i] = 1u;
                    app->manual_home_settle_tick[i] = now_ms;
                }
                if (robot_elapsed_ms(now_ms, app->manual_home_settle_tick[i]) >= SUCTION_SINGLE_SETTLE_MS)
                {
                    app->manual_home_done[i] = 1u;
                    app->remote_moving[i] = 0u;
                }
            }
            else
            {
                app->manual_home_settling[i] = 0u;
            }
            if (app->manual_home_done[i] == 0u &&
                robot_elapsed_ms(now_ms, app->manual_home_tick[i]) > SUCTION_SINGLE_TIMEOUT_MS)
            {
                app->fault[i] = 1u;
            }
        }
        if (app->fault[i] != 0u)
        {
            (void)dm_motor_disable(&app->motors[i]);
        }
    }

    if (app->fault[0] != 0u || app->fault[1] != 0u)
    {
        app->armed = 0u;
        app->boot_phase = SUCTION_BOOT_FAULT;
    }
    else if (app->manual_home_done[0] != 0u && app->manual_home_done[1] != 0u)
    {
        app->armed = 1u;
        app->boot_phase = SUCTION_BOOT_DONE;
    }

    if (app->armed != 0u || app->manual_started[2] != 0u)
    {
        suction_manual_axis_step(app, 2u, now_ms, cmd);
    }
    else
    {
        if (cmd != NULL)
        {
            app->last_motor3_step_total = cmd->motor3_step_total;
        }
        (void)dm_motor_disable(&app->motors[2]);
    }
}

void suction_app_init(suction_app_t *app,
                      dm_motor_tx_fn_t tx_fn,
                      void *tx_ctx,
                      daemon_t *daemons[DM_MOTOR_NUM])
{
    static const uint8_t k_ids[DM_MOTOR_NUM] = {DM_ID_1, DM_ID_2, DM_ID_3};
    static const float k_retract[DM_MOTOR_NUM] = SUCTION_RETRACT_RAD;
    uint8_t i;

    if (app == NULL)
    {
        return;
    }
    memset(app, 0, sizeof(*app));
    app->boot_phase = SUCTION_BOOT_WAIT;
    app->cal_state = 1u;
    app->estop_toggle_mode = DM_MODE_ANGLE_OMEGA;

    for (i = 0u; i < DM_MOTOR_NUM; i++)
    {
        daemon_t *d = (daemons != NULL) ? daemons[i] : NULL;
        app->target_rad[i] = k_retract[i];
        dm_motor_init(&app->motors[i], BSP_CAN_BUS_2, k_ids[i], tx_fn, tx_ctx, d);
        app->motors[i].angle_max_rad = DM_ANGLE_MAX_RAD;
        app->motors[i].omega_max_radps = DM_OMEGA_MAX_RADPS;
        app->motors[i].torque_max_nm = DM_TORQUE_MAX_NM;
        app->motors[i].current_max_a = DM_CURRENT_MAX_A;
    }

    if (SUCTION_CALIBRATION_MODE != 0u)
    {
        dm_motor_t *m = &app->motors[SUCTION_CAL_MOTOR_INDEX];
        m->angle_max_rad = SUCTION_CAL_PMAX_RAD;
        m->omega_max_radps = SUCTION_CAL_VMAX_RADPS;
        m->torque_max_nm = SUCTION_CAL_TMAX_NM;
        dm_motor_set_mode(m, (SUCTION_SINGLE_AUTO_MODE != 0u || SUCTION_PAIR_AUTO_MODE != 0u)
                                 ? DM_MODE_ANGLE_OMEGA
                                 : DM_MODE_MIT);
    }
}

void suction_app_step(suction_app_t *app,
                      uint32_t now_ms,
                      const suction_cmd_t *cmd,
                      uint8_t estop)
{
    uint8_t i;
    if (app == NULL)
    {
        return;
    }

    if (estop != 0u)
    {
        app->armed = 0u;
        for (i = 0u; i < DM_MOTOR_NUM; i++)
        {
            dm_motor_set_mode(&app->motors[i], app->estop_toggle_mode);
            (void)dm_motor_disable(&app->motors[i]);
        }
        app->estop_toggle_mode = (app->estop_toggle_mode == DM_MODE_ANGLE_OMEGA)
                                     ? DM_MODE_MIT
                                     : DM_MODE_ANGLE_OMEGA;
    }
    else if (SUCTION_ANGLE_OBSERVE_MODE != 0u)
    {
        app->armed = 0u;
        for (i = 0u; i < DM_MOTOR_NUM; i++)
        {
            dm_motor_fb_t fb;
            dm_motor_set_mode(&app->motors[i], DM_MODE_ANGLE_OMEGA);
            (void)dm_motor_disable(&app->motors[i]);
            dm_motor_read_fb(&app->motors[i], &fb);
            app->online[i] = suction_fb_online(&fb, now_ms);
        }
    }
    else if (SUCTION_SINGLE_AUTO_MODE != 0u)
    {
        suction_single_auto_step(app, now_ms);
    }
    else if (SUCTION_CALIBRATION_MODE != 0u)
    {
        suction_calibration_step(app, now_ms);
    }
    else
    {
        suction_manual_step(app, now_ms, cmd);
    }

    app->fb.armed = app->armed;
    app->fb.boot_phase = app->boot_phase;
    for (i = 0u; i < DM_MOTOR_NUM; i++)
    {
        dm_motor_fb_t fb;
        dm_motor_read_fb(&app->motors[i], &fb);
        app->fb.online[i] = app->online[i];
        app->fb.fault[i] = app->fault[i];
        app->fb.pos_rad[i] = fb.pos_rad;
    }
}
