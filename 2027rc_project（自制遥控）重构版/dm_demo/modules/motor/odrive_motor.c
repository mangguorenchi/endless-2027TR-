#include "odrive_motor.h"
#include "robot_bus.h"
#include "robot_crit.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float odrive_clamp(float x, float lo, float hi)
{
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

static uint16_t odrive_make_std_id(uint8_t node_id, uint8_t cmd_id)
{
    return (uint16_t)(((uint16_t)(node_id & 0x3Fu) << 5) | (uint16_t)(cmd_id & 0x1Fu));
}

static uint8_t odrive_send_raw(odrive_motor_t *m, uint8_t cmd_id, const uint8_t *data, uint8_t len)
{
    uint8_t ok;
    uint16_t std_id;
    if (m == NULL || m->tx_fn == NULL || m->node_id > 63u)
    {
        return 0u;
    }
    if (len > 0u && data == NULL)
    {
        return 0u;
    }
    std_id = odrive_make_std_id(m->node_id, cmd_id);
    ok = m->tx_fn(m->bus, std_id, data, len, m->tx_ctx);
    if (ok != 0u)
    {
        m->tx_cnt++;
    }
    else
    {
        m->err_cnt++;
    }
    return ok;
}

static uint8_t odrive_send_idle_raw(odrive_motor_t *m)
{
    uint8_t data[4] = {ODRIVE_STATE_IDLE, 0u, 0u, 0u};
    return odrive_send_raw(m, ODRIVE_CMD_SET_AXIS_STATE, data, 4u);
}

void odrive_motor_init(odrive_motor_t *m,
                       bsp_can_bus_t bus,
                       uint8_t node_id,
                       float max_vel_turns_s,
                       odrive_motor_tx_fn_t tx_fn,
                       void *tx_ctx,
                       daemon_t *daemon)
{
    if (m == NULL)
    {
        return;
    }
    memset(m, 0, sizeof(*m));
    if (node_id > 63u)
    {
        return;
    }
    m->bus = bus;
    m->node_id = node_id;
    m->max_vel_turns_s = (max_vel_turns_s > 0.0f) ? max_vel_turns_s : 0.0f;
    m->tx_fn = tx_fn;
    m->tx_ctx = tx_ctx;
    m->daemon = daemon;
}

uint8_t odrive_motor_set_state(odrive_motor_t *m, uint32_t state)
{
    uint8_t data[4];
    if (m == NULL)
    {
        return 0u;
    }
    /* 急停硬拦截：锁存急停后禁止切入任何运行状态，强制发 IDLE 停机 */
    if (robot_estop_is_latched() != 0u && state != ODRIVE_STATE_IDLE)
    {
        (void)odrive_send_idle_raw(m);
        return 0u;
    }
    data[0] = (uint8_t)(state & 0xFFu);
    data[1] = (uint8_t)((state >> 8) & 0xFFu);
    data[2] = (uint8_t)((state >> 16) & 0xFFu);
    data[3] = (uint8_t)((state >> 24) & 0xFFu);
    return odrive_send_raw(m, ODRIVE_CMD_SET_AXIS_STATE, data, 4u);
}

uint8_t odrive_motor_set_vel(odrive_motor_t *m, float vel_turns_s, float torque_ff)
{
    uint8_t data[8];
    if (m == NULL)
    {
        return 0u;
    }
    if (robot_estop_is_latched() != 0u)
    {
        (void)odrive_send_idle_raw(m);
        return 0u;
    }
    if (!isfinite(vel_turns_s) || !isfinite(torque_ff) || m->max_vel_turns_s <= 0.0f)
    {
        return 0u;
    }
    vel_turns_s = odrive_clamp(vel_turns_s, -m->max_vel_turns_s, m->max_vel_turns_s);
    memcpy(data, &vel_turns_s, sizeof(float));
    memcpy(data + 4, &torque_ff, sizeof(float));
    return odrive_send_raw(m, ODRIVE_CMD_SET_INPUT_VEL, data, 8u);
}

uint8_t odrive_motor_clear_errors(odrive_motor_t *m)
{
    uint8_t dummy = 0u;
    return odrive_send_raw(m, ODRIVE_CMD_CLEAR_ERRORS, &dummy, 0u);
}

void odrive_motor_on_rx(const bsp_can_rx_frame_t *frame, void *ctx)
{
    odrive_motor_t *m = (odrive_motor_t *)ctx;
    uint8_t rx_node;
    uint8_t cmd_id;
    uint32_t irq;

    if (m == NULL || frame == NULL || frame->is_ext != 0u)
    {
        return;
    }
    rx_node = (uint8_t)((frame->id >> 5) & 0x3Fu);
    if (rx_node != m->node_id)
    {
        return;
    }
    cmd_id = (uint8_t)(frame->id & 0x1Fu);

    if (cmd_id == ODRIVE_CMD_HEARTBEAT && frame->dlc >= 5u)
    {
        uint32_t axis_err = (uint32_t)frame->data[0] |
                            ((uint32_t)frame->data[1] << 8) |
                            ((uint32_t)frame->data[2] << 16) |
                            ((uint32_t)frame->data[3] << 24);
        uint8_t state = frame->data[4];
        irq = robot_irq_save();
        m->fb.axis_error = axis_err;
        m->fb.current_state = state;
        m->fb.hb_cnt++;
        m->fb.last_hb_ms = frame->tick_ms;
        robot_irq_restore(irq);

        if (m->daemon != NULL)
        {
            daemon_reload(m->daemon, frame->tick_ms);
        }
    }
    else if (cmd_id == ODRIVE_CMD_GET_ENCODER_EST && frame->dlc == 8u)
    {
        float pos = 0.0f;
        float vel = 0.0f;
        memcpy(&pos, frame->data, sizeof(float));
        memcpy(&vel, frame->data + 4, sizeof(float));
        irq = robot_irq_save();
        m->fb.pos_turns = pos;
        m->fb.vel_turns_s = vel;
        m->fb.enc_cnt++;
        m->fb.last_enc_ms = frame->tick_ms;
        robot_irq_restore(irq);

        if (m->daemon != NULL)
        {
            daemon_reload(m->daemon, frame->tick_ms);
        }
    }
}

void odrive_motor_read_fb(const odrive_motor_t *m, odrive_motor_fb_t *out)
{
    uint32_t irq;
    if (m == NULL || out == NULL)
    {
        return;
    }
    irq = robot_irq_save();
    *out = m->fb;
    robot_irq_restore(irq);
}

void odrive_single_ctrl_init(odrive_single_ctrl_t *ctrl,
                             uint8_t run_state,
                             float min_vel_turns_s,
                             float max_vel_turns_s,
                             float stick_deadband_pct,
                             uint32_t hb_timeout_ms)
{
    if (ctrl == NULL)
    {
        return;
    }
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->run_state = run_state;
    ctrl->min_vel_turns_s = (min_vel_turns_s > 0.0f) ? min_vel_turns_s : 0.0f;
    ctrl->max_vel_turns_s = (max_vel_turns_s > ctrl->min_vel_turns_s) ? max_vel_turns_s : ctrl->min_vel_turns_s;
    ctrl->stick_deadband_pct = odrive_clamp(stick_deadband_pct, 0.0f, 95.0f);
    ctrl->hb_timeout_ms = hb_timeout_ms;
}

static void odrive_single_enter_idle(odrive_single_ctrl_t *ctrl,
                                     odrive_motor_t *m,
                                     const odrive_motor_fb_t *fb,
                                     uint8_t is_estop,
                                     uint32_t now_ms)
{
    uint8_t need_send = 0u;
    uint8_t not_idle = (uint8_t)(fb->hb_cnt != 0u && fb->current_state != ODRIVE_STATE_IDLE);

    ctrl->target_vel_turns_s = 0.0f;
    if (ctrl->active != 0u)
    {
        /* 运行中切停机 / 急停：首拍立即下发 IDLE */
        need_send = 1u;
    }
    else if (not_idle != 0u || (is_estop != 0u && ctrl->state_tx_valid == 0u))
    {
        if (ctrl->state_tx_valid == 0u ||
            robot_elapsed_ms(now_ms, ctrl->last_state_tx_ms) >= ODRIVE_IDLE_RETRY_PERIOD_MS)
        {
            need_send = 1u;
        }
    }

    ctrl->active = 0u;
    if (need_send != 0u)
    {
        (void)odrive_motor_set_state(m, ODRIVE_STATE_IDLE);
        ctrl->last_state_tx_ms = now_ms;
        ctrl->state_tx_valid = 1u;
    }
}

void odrive_single_ctrl_step(odrive_single_ctrl_t *ctrl,
                             odrive_motor_t *m,
                             const chassis_cmd_t *cmd,
                             uint8_t estop,
                             uint32_t now_ms)
{
    odrive_motor_fb_t fb;
    uint8_t online;
    uint8_t safe;
    uint8_t want_run = 0u;
    float target_vel = 0.0f;

    if (ctrl == NULL || m == NULL)
    {
        return;
    }

    odrive_motor_read_fb(m, &fb);
    online = (uint8_t)(fb.hb_cnt != 0u &&
                       robot_elapsed_ms(now_ms, fb.last_hb_ms) <= ctrl->hb_timeout_ms);
    ctrl->online = online;
    ctrl->fault = (uint8_t)(fb.axis_error != 0u);

    safe = (uint8_t)(estop == 0u &&
                     robot_estop_is_latched() == 0u &&
                     cmd != NULL &&
                     cmd->enable != 0u &&
                     online != 0u &&
                     ctrl->fault == 0u);

    if (safe == 0u)
    {
        odrive_single_enter_idle(ctrl, m, &fb, (uint8_t)(estop != 0u || robot_estop_is_latched() != 0u), now_ms);
        return;
    }

    if (ctrl->run_state == ODRIVE_STATE_SENSORLESS_CONTROL)
    {
        /* 无感模式仅支持正转且转速不得低于 min_vel_turns_s；左摇杆前推超死区即启动 */
        if (cmd->vx_pct >= ctrl->stick_deadband_pct)
        {
            float span = 100.0f - ctrl->stick_deadband_pct;
            float frac = (span > 1e-3f) ? ((cmd->vx_pct - ctrl->stick_deadband_pct) / span) : 1.0f;
            float scale = odrive_clamp(cmd->speed_scale, 0.2f, 1.0f);
            frac = odrive_clamp(frac, 0.0f, 1.0f);
            target_vel = ctrl->min_vel_turns_s + frac * (ctrl->max_vel_turns_s - ctrl->min_vel_turns_s) * scale;
            want_run = 1u;
        }
        else
        {
            want_run = 0u;
        }
    }
    else
    {
        /* 有感闭环模式支持正反转与零速驻车 */
        float scale = odrive_clamp(cmd->speed_scale, 0.0f, 1.0f);
        want_run = 1u;
        if (fabsf(cmd->vx_pct) < ctrl->stick_deadband_pct)
        {
            target_vel = 0.0f;
        }
        else
        {
            float sign = (cmd->vx_pct > 0.0f) ? 1.0f : -1.0f;
            float span = 100.0f - ctrl->stick_deadband_pct;
            float frac = (span > 1e-3f) ? ((fabsf(cmd->vx_pct) - ctrl->stick_deadband_pct) / span) : 1.0f;
            frac = odrive_clamp(frac, 0.0f, 1.0f);
            target_vel = sign * frac * ctrl->max_vel_turns_s * scale;
        }
    }

    if (want_run == 0u)
    {
        odrive_single_enter_idle(ctrl, m, &fb, 0u, now_ms);
        return;
    }

    ctrl->target_vel_turns_s = target_vel;

    /* 1. 先周期下发目标转速（0x0D，启动首拍立即下发，确保无感切入目标已就位） */
    if (ctrl->active == 0u ||
        ctrl->vel_tx_valid == 0u ||
        robot_elapsed_ms(now_ms, ctrl->last_vel_tx_ms) >= ODRIVE_VEL_TX_PERIOD_MS)
    {
        (void)odrive_motor_set_vel(m, target_vel, 0.0f);
        ctrl->last_vel_tx_ms = now_ms;
        ctrl->vel_tx_valid = 1u;
    }

    /* 2. 若轴尚未处于目标运行状态，发送状态切换指令（0x07，200ms 限流防重复触发无感斜坡） */
    if (fb.current_state != ctrl->run_state)
    {
        if (ctrl->active == 0u ||
            ctrl->state_tx_valid == 0u ||
            robot_elapsed_ms(now_ms, ctrl->last_state_tx_ms) >= ODRIVE_STATE_TX_PERIOD_MS)
        {
            (void)odrive_motor_set_state(m, ctrl->run_state);
            ctrl->last_state_tx_ms = now_ms;
            ctrl->state_tx_valid = 1u;
        }
    }
    ctrl->active = 1u;
}
