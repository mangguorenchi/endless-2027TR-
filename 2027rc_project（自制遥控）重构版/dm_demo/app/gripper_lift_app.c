#include "gripper_lift_app.h"
#include "ramp.h"
#include "robot_config.h"
#include "robot_crit.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

int32_t gl_output_turns_to_counts(int32_t turns)
{
    return (int32_t)(((int64_t)turns * LIFT_COUNTS_PER_TURN * LIFT_GEAR_RATIO_NUM +
                      (LIFT_GEAR_RATIO_DEN / 2)) / LIFT_GEAR_RATIO_DEN);
}

static int16_t gl_grip_stop_fault(gripper_lift_app_t *app, uint8_t fault)
{
    app->grip_fault = fault;
    app->grip_state = GRIP_FAULT;
    app->grip_abort_active = 0u;
    app->grip_cmd_abs = 0;
    app->grip_output = 0;
    return 0;
}

static int16_t gl_lift_stop_fault(gripper_lift_app_t *app, uint8_t fault)
{
    app->lift_fault = fault;
    app->lift_state = LIFT_FAULT;
    app->lift_output = 0;
    app->lift_pid.integral = 0.0f;
    return 0;
}

static void gl_grip_begin_move(gripper_lift_app_t *app,
                               gl_grip_state_t next_state,
                               uint32_t now_ms,
                               int32_t encoder)
{
    app->grip_state = next_state;
    app->grip_abort_active = 0u;
    app->grip_move_tick = now_ms;
    app->grip_contact_tick = now_ms;
    app->grip_contact_encoder = encoder;
    app->grip_filtered_current = 0.0f;
    app->grip_pid.integral = 0.0f;
}

/* 运动中反相软停：先按 GRIP_CURRENT_RAMP_STEP 斜坡降到 0（~50ms），再切换新状态并重置计时 */
static void gl_grip_soft_transition(gripper_lift_app_t *app,
                                    gl_grip_state_t next_state,
                                    uint32_t now_ms,
                                    int32_t encoder)
{
    if (app->grip_output != 0)
    {
        app->grip_abort_active = 1u;
        app->grip_abort_next = next_state;
    }
    else
    {
        gl_grip_begin_move(app, next_state, now_ms, encoder);
    }
}

static void gl_lift_begin_home(gripper_lift_app_t *app,
                               uint32_t now_ms,
                               const dji_motor_fb_t *f,
                               uint8_t is_boot_homing)
{
    app->lift_state = LIFT_HOMING;
    app->lift_is_boot_homing = is_boot_homing;
    app->lift_move_tick = now_ms;
    app->lift_contact_tick = now_ms;
    app->lift_contact_encoder = (f != NULL) ? f->total_encoder : 0;
    app->lift_filtered_current = 0.0f;
    mech_speed_pid_reset(&app->lift_pid, 0.0f);
    app->lift_home_valid = 0u;
    app->lift_jog_active = 0u;
    app->lift_settling = 0u;
}

/* 抬升软停：立即以当前编码器为目标转入 LIFT_HOLDING，有保持电流不掉件 */
static void gl_lift_soft_stop(gripper_lift_app_t *app, const dji_motor_fb_t *f)
{
    if (f == NULL)
    {
        return;
    }
    if (app->lift_state == LIFT_RAISING || app->lift_state == LIFT_HOLDING)
    {
        app->lift_target_encoder = f->total_encoder;
        app->lift_state = LIFT_HOLDING;
        app->lift_settling = 0u;
        app->lift_jog_active = 0u;
        mech_speed_pid_reset(&app->lift_pid, -(float)f->speed_rpm * GRIP_PI / 30.0f);
    }
}

static int32_t gl_calc_preset_target(const gripper_lift_app_t *app, uint8_t op)
{
    int32_t turns = (op == (uint8_t)GL_OP_BALL) ? LIFT_BALL_TURNS : LIFT_BLOCK_TURNS;
    int32_t rotor_counts = gl_output_turns_to_counts(turns);
    if (op == (uint8_t)GL_OP_BALL)
    {
        rotor_counts -= LIFT_BALL_LOWER_ROTOR_TURNS * LIFT_COUNTS_PER_TURN;
    }
    return app->lift_home_encoder - LIFT_HOME_DIRECTION * rotor_counts;
}

static void gl_lift_begin_raise(gripper_lift_app_t *app, uint32_t now_ms, uint8_t op)
{
    int32_t new_target = gl_calc_preset_target(app, op);
    /* 若已经在向同一目标上升，保持原 PID 积分与计时不被重复键打断 */
    if (app->lift_state == LIFT_RAISING && app->lift_target_encoder == new_target)
    {
        return;
    }
    app->lift_target_encoder = new_target;
    app->lift_state = LIFT_RAISING;
    app->lift_move_tick = now_ms;
    app->lift_settling = 0u;
    app->lift_jog_active = 0u;
    mech_speed_pid_reset(&app->lift_pid, 0.0f);
    app->grab_state = GRAB_LIFTING;
}

static void gl_lift_jog_advance(gripper_lift_app_t *app, const dji_motor_fb_t *f)
{
    int32_t max_travel = gl_output_turns_to_counts(LIFT_BALL_TURNS);
    int32_t height = -LIFT_HOME_DIRECTION * (f->total_encoder - app->lift_home_encoder);
    int32_t lead = (int32_t)(LIFT_JOG_RPM / LIFT_POSITION_KP_RPM * (float)LIFT_COUNTS_PER_TURN);
    height += (app->lift_jog_dir > 0) ? lead : -lead;
    if (height < 0)
    {
        height = 0;
    }
    if (height > max_travel)
    {
        height = max_travel;
    }
    app->lift_target_encoder = app->lift_home_encoder - LIFT_HOME_DIRECTION * height;
    app->lift_state = LIFT_HOLDING;
    app->lift_settling = 0u;
    app->lift_jog_active = 1u;
    if (app->grab_state != GRAB_CLAMPING)
    {
        app->grab_state = GRAB_HOLDING;
    }
}

static uint8_t gl_grip_at_stop(gripper_lift_app_t *app,
                               uint32_t now_ms,
                               const dji_motor_fb_t *f,
                               int8_t dir_sign,
                               int16_t cur_limit)
{
    int32_t travel;
    app->grip_filtered_current += GRIP_CURRENT_FILTER_ALPHA *
        ((float)((int32_t)dir_sign * (int32_t)f->current_raw) - app->grip_filtered_current);
    travel = f->total_encoder - app->grip_contact_encoder;
    if (robot_elapsed_ms(now_ms, app->grip_move_tick) < GRIP_START_IGNORE_MS ||
        app->grip_filtered_current < GRIP_STOP_CURRENT_RATIO * (float)cur_limit ||
        f->speed_rpm > GRIP_STILL_RPM || f->speed_rpm < -GRIP_STILL_RPM ||
        travel > GRIP_STILL_COUNTS || travel < -GRIP_STILL_COUNTS)
    {
        app->grip_contact_tick = now_ms;
        app->grip_contact_encoder = f->total_encoder;
    }
    return (uint8_t)(robot_elapsed_ms(now_ms, app->grip_contact_tick) >= GRIP_CONTACT_MS);
}

static int16_t gl_grip_control_current(gripper_lift_app_t *app, const dji_motor_fb_t *f)
{
    float target_rpm = (app->grip_state == GRIP_OPENING)
                           ? ((float)(-GRIP_DIRECTION) * GRIP_OPEN_RPM)
                           : ((float)GRIP_DIRECTION * GRIP_CLOSE_RPM);
    float limit = (app->grip_state == GRIP_OPENING) ? (float)GRIP_OPEN_CURRENT : (float)GRIP_CURRENT;
    float out = mech_speed_pid_step(&app->grip_pid,
                                    target_rpm * GRIP_PI / 30.0f,
                                    (float)f->speed_rpm * GRIP_PI / 30.0f,
                                    GRIP_PID_KP,
                                    GRIP_PID_KI,
                                    GRIP_PID_KD,
                                    GRIP_CONTROL_PERIOD_S,
                                    limit,
                                    GRIP_INTEGRAL_LIMIT_RATIO);
    app->grip_cmd_abs = (int16_t)fabsf(out);
    app->grip_output = ramp_i16_step((int16_t)out, app->grip_output, GRIP_CURRENT_RAMP_STEP);
    return app->grip_output;
}

static int16_t gl_lift_control_speed(gripper_lift_app_t *app,
                                     float target_rpm,
                                     const dji_motor_fb_t *f,
                                     float limit)
{
    float kp = (app->lift_jog_active != 0u) ? LIFT_JOG_PID_KP : GRIP_PID_KP;
    float ki = (app->lift_jog_active != 0u) ? LIFT_JOG_PID_KI : GRIP_PID_KI;
    float out = mech_speed_pid_step(&app->lift_pid,
                                    target_rpm * GRIP_PI / 30.0f,
                                    (float)f->speed_rpm * GRIP_PI / 30.0f,
                                    kp,
                                    ki,
                                    GRIP_PID_KD,
                                    GRIP_CONTROL_PERIOD_S,
                                    limit,
                                    GRIP_INTEGRAL_LIMIT_RATIO);
    app->lift_output = ramp_i16_step((int16_t)out, app->lift_output, GRIP_CURRENT_RAMP_STEP);
    return app->lift_output;
}

static int16_t gl_grip_step(gripper_lift_app_t *app, uint32_t now_ms, const dji_motor_fb_t *f)
{
    if (f == NULL)
    {
        return gl_grip_stop_fault(app, 4u);
    }
    if (app->grip_state == GRIP_FAULT)
    {
        return gl_grip_stop_fault(app, app->grip_fault);
    }
    if (f->rx_frames == 0u)
    {
        if (robot_elapsed_ms(now_ms, app->grip_boot_tick) >= GRIP_WAIT_RX_MS)
        {
            return gl_grip_stop_fault(app, 1u);
        }
        app->grip_cmd_abs = 0;
        app->grip_output = 0;
        return 0;
    }
    if (robot_elapsed_ms(now_ms, f->last_rx_ms) > GRIP_RX_TIMEOUT_MS)
    {
        return gl_grip_stop_fault(app, 2u);
    }
    if (app->grip_feedback_seen == 0u)
    {
        app->grip_feedback_seen = 1u;
        gl_grip_begin_move(app, GRIP_OPENING, now_ms, f->total_encoder);
    }

    /* 软停过渡：先按斜坡将电流降回 0，再无缝切到下一动作并重置计时器 */
    if (app->grip_abort_active != 0u)
    {
        app->grip_output = ramp_i16_step(0, app->grip_output, GRIP_CURRENT_RAMP_STEP);
        app->grip_cmd_abs = (int16_t)fabsf((float)app->grip_output);
        if (app->grip_output == 0)
        {
            gl_grip_begin_move(app, app->grip_abort_next, now_ms, f->total_encoder);
        }
        return app->grip_output;
    }

    if (app->grip_state == GRIP_HOLDING || app->grip_state == GRIP_OPENED)
    {
        app->grip_cmd_abs = 0;
        app->grip_output = 0;
        return 0;
    }

    if (app->grip_state == GRIP_OPENING &&
        robot_elapsed_ms(now_ms, app->grip_move_tick) >= GRIP_OPEN_TIMEOUT_MS)
    {
        return gl_grip_stop_fault(app, 3u);
    }
    if (app->grip_state == GRIP_OPENING &&
        gl_grip_at_stop(app, now_ms, f, (int8_t)(-GRIP_DIRECTION), GRIP_OPEN_CURRENT) != 0u)
    {
        app->grip_pid.integral = 0.0f;
        app->grip_state = GRIP_OPENED;
        app->grip_cmd_abs = 0;
        app->grip_output = 0;
        return 0;
    }
    if (app->grip_state == GRIP_CLOSING &&
        gl_grip_at_stop(app, now_ms, f, (int8_t)GRIP_DIRECTION, GRIP_CURRENT) != 0u)
    {
        app->grip_pid.integral = 0.0f;
        app->grip_state = GRIP_CLOSED;
    }
    return gl_grip_control_current(app, f);
}

static int16_t gl_lift_step(gripper_lift_app_t *app, uint32_t now_ms, const dji_motor_fb_t *f)
{
    int32_t travel;
    float home_rpm;

    if (app->lift_state == LIFT_FAULT)
    {
        return 0;
    }
    if (f == NULL)
    {
        return gl_lift_stop_fault(app, 4u);
    }
    if (LIFT_HOME_DIRECTION != 1 && LIFT_HOME_DIRECTION != -1)
    {
        return gl_lift_stop_fault(app, 5u);
    }
    if (f->rx_frames == 0u)
    {
        if (robot_elapsed_ms(now_ms, app->lift_boot_tick) >= LIFT_WAIT_RX_MS)
        {
            return gl_lift_stop_fault(app, 1u);
        }
        return 0;
    }
    if (robot_elapsed_ms(now_ms, f->last_rx_ms) > LIFT_RX_TIMEOUT_MS)
    {
        return gl_lift_stop_fault(app, 2u);
    }

    /* 滑块点动：允许在 HOMED/RAISING/HOLDING 期间对称抢占预设抬升，但不打断回零 */
    if (app->lift_jog_dir != 0 && app->lift_home_valid != 0u && app->grab_state != GRAB_RETURNING &&
        (app->lift_state == LIFT_HOMED || app->lift_state == LIFT_RAISING || app->lift_state == LIFT_HOLDING))
    {
        app->pending_op = (uint8_t)GL_OP_NONE;
        gl_lift_jog_advance(app, f);
    }
    else if (app->lift_jog_active != 0u)
    {
        gl_lift_soft_stop(app, f);
    }

    if (app->lift_state == LIFT_HOMED)
    {
        return 0;
    }
    if (app->lift_state == LIFT_RAISING || app->lift_state == LIFT_HOLDING)
    {
        float target_rpm = ((float)app->lift_target_encoder - (float)f->total_encoder) /
                           (float)LIFT_COUNTS_PER_TURN * LIFT_POSITION_KP_RPM;
        if (app->lift_state == LIFT_RAISING)
        {
            if (fabsf((float)app->lift_target_encoder - (float)f->total_encoder) <= (float)LIFT_POSITION_TOL_COUNTS &&
                f->speed_rpm <= LIFT_STILL_RPM && f->speed_rpm >= -LIFT_STILL_RPM)
            {
                if (app->lift_settling == 0u)
                {
                    app->lift_settling = 1u;
                    app->lift_settle_tick = now_ms;
                }
                if (robot_elapsed_ms(now_ms, app->lift_settle_tick) >= LIFT_POSITION_SETTLE_MS)
                {
                    app->lift_state = LIFT_HOLDING;
                }
            }
            else
            {
                app->lift_settling = 0u;
            }
        }
        if (target_rpm > LIFT_MOVE_RPM)
        {
            target_rpm = LIFT_MOVE_RPM;
        }
        if (target_rpm < -LIFT_MOVE_RPM)
        {
            target_rpm = -LIFT_MOVE_RPM;
        }
        if (app->lift_jog_active != 0u)
        {
            if (target_rpm > LIFT_JOG_RPM)
            {
                target_rpm = LIFT_JOG_RPM;
            }
            if (target_rpm < -LIFT_JOG_RPM)
            {
                target_rpm = -LIFT_JOG_RPM;
            }
        }
        return gl_lift_control_speed(app,
                                     target_rpm,
                                     f,
                                     (app->lift_jog_active != 0u) ? (float)LIFT_JOG_CURRENT : (float)LIFT_POSITION_CURRENT);
    }

    if (app->lift_state == LIFT_WAITING)
    {
        gl_lift_begin_home(app, now_ms, f, 1u);
    }
    if (robot_elapsed_ms(now_ms, app->lift_move_tick) >= LIFT_HOME_TIMEOUT_MS)
    {
        return gl_lift_stop_fault(app, 3u);
    }

    /* 上电首次自动回零用 LIFT_BOOT_HOME_RPM(375)/3500，按键复位下降用 LIFT_RESET_DOWN_RPM(937.5)/6000 */
    home_rpm = (app->lift_is_boot_homing != 0u) ? LIFT_BOOT_HOME_RPM : LIFT_RESET_DOWN_RPM;
    {
        float home_cur_limit = (app->lift_is_boot_homing != 0u)
                                   ? (float)LIFT_BOOT_HOME_CURRENT
                                   : (float)LIFT_HOME_CURRENT;
        /* 按当前回零转速的理论堵转比例电流自适应设定止挡门限（解决 375 rpm 时 P=2356 远低于原 4500 门限导致永不判底） */
        float stall_p_cur = GRIP_PID_KP * home_rpm * GRIP_PI / 30.0f;
        float expected_stall = (stall_p_cur < home_cur_limit) ? stall_p_cur : home_cur_limit;
        float stop_cur_th = LIFT_STOP_CURRENT_RATIO * expected_stall;
        int16_t cur;
        int32_t down_rpm;
        int32_t home_dir_cur;

        if (stop_cur_th < LIFT_STOP_CURRENT_MIN)
        {
            stop_cur_th = LIFT_STOP_CURRENT_MIN;
        }

        app->lift_filtered_current += GRIP_CURRENT_FILTER_ALPHA *
            ((float)(LIFT_HOME_DIRECTION * (int32_t)f->current_raw) - app->lift_filtered_current);
        travel = f->total_encoder - app->lift_contact_encoder;
        if (robot_elapsed_ms(now_ms, app->lift_move_tick) < LIFT_START_IGNORE_MS ||
            app->lift_filtered_current < stop_cur_th ||
            f->speed_rpm > LIFT_STILL_RPM || f->speed_rpm < -LIFT_STILL_RPM ||
            travel > LIFT_STILL_COUNTS || travel < -LIFT_STILL_COUNTS)
        {
            app->lift_contact_tick = now_ms;
            app->lift_contact_encoder = f->total_encoder;
        }
        if (robot_elapsed_ms(now_ms, app->lift_contact_tick) >= LIFT_CONTACT_MS)
        {
            app->lift_state = LIFT_HOMED;
            app->lift_is_boot_homing = 0u;
            app->lift_output = 0;
            app->lift_pid.integral = 0.0f;
            app->lift_home_encoder = f->total_encoder;
            app->lift_target_encoder = f->total_encoder;
            app->lift_home_valid = 1u;
            return 0;
        }

        /* 防反拽保护：仅重力下坠超速时允许轻度反向制动；一旦降速到目标内或静止，立刻钳掉向上残留电流。 */
        cur = gl_lift_control_speed(app, (float)LIFT_HOME_DIRECTION * home_rpm, f, home_cur_limit);
        down_rpm = (int32_t)LIFT_HOME_DIRECTION * (int32_t)f->speed_rpm;
        home_dir_cur = (int32_t)LIFT_HOME_DIRECTION * (int32_t)cur;
        if (down_rpm <= (int32_t)home_rpm && home_dir_cur < 0)
        {
            app->lift_output = 0;
            app->lift_pid.integral = 0.0f;
            cur = 0;
        }
        return cur;
    }
}

void gripper_lift_app_init(gripper_lift_app_t *app, uint32_t now_ms)
{
    if (app == NULL)
    {
        return;
    }
    memset(app, 0, sizeof(*app));
    app->grip_boot_tick = now_ms;
    app->lift_boot_tick = now_ms;
    app->lift_state = LIFT_WAITING;
    app->grab_state = GRAB_IDLE;
    gl_grip_begin_move(app, GRIP_OPENING, now_ms, 0);
}

void gripper_lift_app_step(gripper_lift_app_t *app,
                           uint32_t now_ms,
                           const gripper_lift_cmd_t *cmd,
                           const dji_motor_fb_t *grip_fb,
                           const dji_motor_fb_t *lift_fb,
                           uint8_t estop,
                           int16_t *out_grip_current,
                           int16_t *out_lift_current)
{
    uint8_t new_op = (uint8_t)GL_OP_NONE;
    int16_t grip_cur = 0;
    int16_t lift_cur = 0;
    uint8_t reset_zero_tick = 0u;

    if (out_grip_current != NULL) { *out_grip_current = 0; }
    if (out_lift_current != NULL) { *out_lift_current = 0; }
    if (app == NULL) { return; }

    /* 急停硬切断：立即零电流并清空排队动作 */
    if (estop != 0u)
    {
        app->grip_output = 0;
        app->grip_cmd_abs = 0;
        app->lift_output = 0;
        app->lift_jog_dir = 0;
        app->lift_jog_active = 0u;
        app->pending_op = (uint8_t)GL_OP_NONE;
        if (cmd != NULL)
        {
            app->last_cmd_seq = cmd->cmd_seq;
        }
        goto publish_fb;
    }

    if (cmd != NULL)
    {
        if (cmd->cmd_seq != app->last_cmd_seq)
        {
            app->last_cmd_seq = cmd->cmd_seq;
            new_op = cmd->op;
        }
        app->lift_jog_dir = (new_op != (uint8_t)GL_OP_NONE) ? 0 : cmd->jog_dir;
    }
    else
    {
        app->lift_jog_dir = 0;
    }

    /* 先运行反馈保护与底层状态步进 */
    grip_cur = gl_grip_step(app, now_ms, grip_fb);
    lift_cur = gl_lift_step(app, now_ms, lift_fb);

    if (app->grip_fault != 0u || app->lift_fault != 0u)
    {
        app->grab_state = GRAB_FAULT;
        app->pending_op = (uint8_t)GL_OP_NONE;
        grip_cur = gl_grip_stop_fault(app, (app->grip_fault != 0u) ? app->grip_fault : 5u);
        lift_cur = gl_lift_stop_fault(app, (app->lift_fault != 0u) ? app->lift_fault : 7u);
        goto publish_fb;
    }

    /* 统一动作抢占仲裁（安全底线：未归零拒绝抬升、归零中不可打断、故障锁存不响应） */
    if (new_op == (uint8_t)GL_OP_OPEN_RESET)
    {
        app->pending_op = (uint8_t)GL_OP_NONE;
        app->grab_state = GRAB_RETURNING;
        if (grip_fb != NULL && grip_fb->rx_frames != 0u &&
            app->grip_state != GRIP_OPENING && app->grip_state != GRIP_OPENED)
        {
            gl_grip_soft_transition(app, GRIP_OPENING, now_ms, grip_fb->total_encoder);
        }
        if (lift_fb != NULL && lift_fb->rx_frames != 0u &&
            app->lift_state != LIFT_WAITING && app->lift_state != LIFT_HOMING)
        {
            gl_lift_begin_home(app, now_ms, lift_fb, 0u);
        }
        reset_zero_tick = 1u;
    }
    else if (new_op == (uint8_t)GL_OP_CLAMP)
    {
        if (grip_fb != NULL && grip_fb->rx_frames != 0u &&
            app->lift_state != LIFT_WAITING && app->lift_state != LIFT_HOMING)
        {
            app->pending_op = (uint8_t)GL_OP_NONE;
            gl_lift_soft_stop(app, lift_fb);
            if (app->grip_state != GRIP_CLOSING && app->grip_state != GRIP_CLOSED)
            {
                gl_grip_soft_transition(app, GRIP_CLOSING, now_ms, grip_fb->total_encoder);
            }
            app->grab_state = GRAB_CLAMPING;
        }
    }
    else if (new_op == (uint8_t)GL_OP_BALL || new_op == (uint8_t)GL_OP_BLOCK)
    {
        if (app->lift_home_valid != 0u &&
            app->lift_state != LIFT_WAITING && app->lift_state != LIFT_HOMING)
        {
            if (app->grip_state == GRIP_OPENED && app->grip_abort_active == 0u)
            {
                app->pending_op = (uint8_t)GL_OP_NONE;
                gl_lift_begin_raise(app, now_ms, new_op);
            }
            else if (grip_fb != NULL && grip_fb->rx_frames != 0u)
            {
                /* 夹爪尚未张开：先软停抬升原地保持，令夹爪平滑张开，排队等张开到位再自动抬升 */
                gl_lift_soft_stop(app, lift_fb);
                app->pending_op = new_op;
                if (app->grip_state != GRIP_OPENING)
                {
                    gl_grip_soft_transition(app, GRIP_OPENING, now_ms, grip_fb->total_encoder);
                }
                app->grab_state = GRAB_LIFTING;
            }
        }
    }

    /* 消费异步排队的抬升动作（等夹爪安全张开到 GRIP_OPENED 后启动） */
    if ((app->pending_op == (uint8_t)GL_OP_BALL || app->pending_op == (uint8_t)GL_OP_BLOCK) &&
        app->grip_state == GRIP_OPENED && app->grip_abort_active == 0u &&
        app->lift_home_valid != 0u && app->lift_state != LIFT_HOMING)
    {
        uint8_t op = app->pending_op;
        app->pending_op = (uint8_t)GL_OP_NONE;
        gl_lift_begin_raise(app, now_ms, op);
    }

    if (reset_zero_tick != 0u)
    {
        lift_cur = 0;
        app->lift_output = 0;
        if (app->grip_abort_active == 0u)
        {
            grip_cur = 0;
            app->grip_output = 0;
        }
    }

    if (app->grab_state == GRAB_LIFTING && app->lift_state == LIFT_HOLDING &&
        app->pending_op == (uint8_t)GL_OP_NONE)
    {
        app->grab_state = GRAB_HOLDING;
    }
    if (app->grab_state == GRAB_RETURNING &&
        (app->lift_state == LIFT_HOMED || app->lift_state == LIFT_HOLDING) &&
        app->grip_state == GRIP_OPENED && app->grip_abort_active == 0u)
    {
        app->grab_state = GRAB_IDLE;
    }

publish_fb:
    app->fb.gripper_state = (uint8_t)app->grip_state;
    app->fb.gripper_fault = app->grip_fault;
    app->fb.lift_state = (uint8_t)app->lift_state;
    app->fb.lift_fault = app->lift_fault;
    app->fb.grab_state = (uint8_t)app->grab_state;
    app->fb.lift_home_valid = app->lift_home_valid;
    app->fb.gripper_output = app->grip_output;
    app->fb.lift_output = app->lift_output;
    app->fb.lift_target_encoder = app->lift_target_encoder;

    if (out_grip_current != NULL) { *out_grip_current = grip_cur; }
    if (out_lift_current != NULL) { *out_lift_current = lift_cur; }
}
