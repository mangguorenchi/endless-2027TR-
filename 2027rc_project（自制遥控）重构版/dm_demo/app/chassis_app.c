#include "chassis_app.h"
#include "ramp.h"
#include "robot_config.h"
#include "robot_crit.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define CHASSIS_DEG_TO_RAD 0.0174532925f
#define CHASSIS_TWO_PI     6.283185307f
#define CHASSIS_PI         3.1415926535f

static float chassis_wrap_rad(float rad)
{
    while (rad > CHASSIS_PI)
    {
        rad -= CHASSIS_TWO_PI;
    }
    while (rad < -CHASSIS_PI)
    {
        rad += CHASSIS_TWO_PI;
    }
    return rad;
}

static uint8_t chassis_eval_heading_hold(chassis_app_t *app,
                                         const chassis_cmd_t *cmd,
                                         const imu_data_t *imu,
                                         uint32_t now_ms)
{
    uint8_t imu_fresh;
    uint8_t moving;
    uint8_t turning_active;
    uint8_t still_now;

    /* 仅当 IMU 数据有效且未超时才刷新当前航向，杜绝上电未收首帧时跳成 0° 翻转方向 */
    imu_fresh = (uint8_t)(imu != NULL &&
                          imu->valid != 0u &&
                          robot_elapsed_ms(now_ms, imu->last_tick_ms) < CHASSIS_YAW_TIMEOUT_MS);
    if (imu_fresh != 0u)
    {
        app->current_yaw_deg = imu->yaw_deg;
    }

    if (cmd->heading_enable == 0u || imu_fresh == 0u)
    {
        app->heading_ready = 0u;
        app->was_turning = 0u;
        app->heading_wait_settle = 0u;
        app->heading_vw_out = 0.0f;
        pid_reset(&app->yaw_pid);
        return 0u;
    }

    moving = (uint8_t)(cmd->vx_pct != 0.0f || cmd->vy_pct != 0.0f);
    turning_active = (uint8_t)(cmd->vw_pct != 0.0f || fabsf(app->plan_vw_pct) > 1.0f);

    /* 正在旋转或旋转斜坡尚未归零：退出锁头并标记 was_turning，避免松杆瞬间回弹反拽 */
    if (turning_active != 0u)
    {
        app->heading_ready = 0u;
        app->was_turning = 1u;
        app->heading_wait_settle = 0u;
        app->heading_vw_out = 0.0f;
        pid_reset(&app->yaw_pid);
        return 0u;
    }

    /* 完全静止不推平移杆：释放锁头防止原地与地面摩擦嗡响；仅当车身确实停转后才清 was_turning */
    if (moving == 0u)
    {
        app->heading_ready = 0u;
        if (fabsf(imu->gyro_z_dps) <= CHASSIS_YAW_STILL_DPS)
        {
            app->was_turning = 0u;
        }
        app->heading_wait_settle = 0u;
        app->heading_vw_out = 0.0f;
        pid_reset(&app->yaw_pid);
        return 0u;
    }

    if (app->heading_ready != 0u)
    {
        return 1u;
    }

    still_now = (uint8_t)(fabsf(imu->gyro_z_dps) <= CHASSIS_YAW_STILL_DPS);

    /* 刚从静止直行起步且车身本就未旋转：立即锁角防起步偏头 */
    if (app->was_turning == 0u && still_now != 0u)
    {
        app->target_yaw_deg = app->current_yaw_deg;
        app->heading_ready = 1u;
        app->heading_wait_settle = 0u;
        app->heading_vw_out = 0.0f;
        pid_reset(&app->yaw_pid);
        return 1u;
    }

    /* 刚松开旋转杆或车身仍在转动：等待惯性自然刹停再捕获目标航向 */
    if (app->heading_wait_settle == 0u)
    {
        app->heading_wait_settle = 1u;
        app->heading_settle_since_ms = now_ms;
        return 0u;
    }

    {
        uint32_t waited_ms = robot_elapsed_ms(now_ms, app->heading_settle_since_ms);
        if ((waited_ms >= CHASSIS_YAW_LOCK_DELAY_MS && still_now != 0u) ||
            waited_ms >= CHASSIS_YAW_LOCK_MAX_WAIT_MS)
        {
            app->target_yaw_deg = app->current_yaw_deg;
            app->heading_ready = 1u;
            app->was_turning = 0u;
            app->heading_wait_settle = 0u;
            app->heading_vw_out = 0.0f;
            pid_reset(&app->yaw_pid);
            return 1u;
        }
    }
    return 0u;
}

void chassis_app_init(chassis_app_t *app)
{
    uint8_t i;
    if (app == NULL)
    {
        return;
    }
    memset(app, 0, sizeof(*app));
    app->wheel_radius_m = CHASSIS_WHEEL_RADIUS_M;
    app->chassis_radius_m = CHASSIS_RADIUS_M;
    app->target_yaw_deg = 180.0f;
    app->current_yaw_deg = 180.0f;

    /* 航向环参数快照（供 Watch 观测；实际控制采用软死区 P + 真角速度阻尼） */
    pid_param_init(&app->yaw_pid,
                   PID_Position,
                   CHASSIS_YAW_MAX_VW,
                   0.5f,
                   0.2f,
                   CHASSIS_YAW_DEADBAND_DEG * CHASSIS_DEG_TO_RAD,
                   10.0f,
                   CHASSIS_YAW_KP,
                   0.0f,
                   CHASSIS_YAW_KD_GYRO);

    /* 四轮速度环 PID（RB 下标 2 单独用 CHASSIS_RB_PID_KP=4.0） */
    for (i = 0u; i < 4u; i++)
    {
        float kp = (i == 2u) ? CHASSIS_RB_PID_KP : CHASSIS_PID_KP;
        pid_param_init(&app->wheel_pid[i],
                       PID_Position,
                       CHASSIS_CURRENT_LIMIT,
                       CHASSIS_PID_INTEGRAL_LIMIT,
                       CHASSIS_PID_SEPARATE_RPM,
                       0.0f,
                       10000.0f,
                       kp,
                       CHASSIS_PID_KI,
                       CHASSIS_PID_KD);
        app->wheel_pid[i].d_on_measure = 1u;
    }
}

void chassis_app_step(chassis_app_t *app,
                      const chassis_cmd_t *cmd,
                      const imu_data_t *imu,
                      const dji_motor_fb_t wheel_fb[4],
                      uint8_t estop,
                      uint32_t now_ms,
                      int16_t out_can_slots[4])
{
    static const uint8_t k_wheel_ids[4] = {
        CHASSIS_MOTOR_ID_LF, CHASSIS_MOTOR_ID_RF, CHASSIS_MOTOR_ID_RB, CHASSIS_MOTOR_ID_LB
    };
    static const float k_wheel_dir[4] = {
        CHASSIS_DIR_LF, CHASSIS_DIR_RF, CHASSIS_DIR_RB, CHASSIS_DIR_LB
    };
    uint8_t i;
    uint8_t safe;
    uint8_t online_mask = 0u;
    uint8_t heading_locked = 0u;
    float world_vx, world_vy, world_vw;
    float yaw_rad, cos_y, sin_y;
    float rob_vx, rob_vy, rob_vw;
    float lx, ly, w_term;
    float wheel_mps[4];

    if (out_can_slots != NULL)
    {
        memset(out_can_slots, 0, sizeof(int16_t) * 4u);
    }
    if (app == NULL || cmd == NULL || wheel_fb == NULL || out_can_slots == NULL)
    {
        return;
    }

    safe = (uint8_t)(estop == 0u && cmd->enable != 0u);
    for (i = 0u; i < 4u; i++)
    {
        uint8_t w_ok = (uint8_t)(wheel_fb[i].rx_frames != 0u &&
                                 robot_elapsed_ms(now_ms, wheel_fb[i].last_rx_ms) <= CHASSIS_FEEDBACK_TIMEOUT_MS);
        app->fb.wheel_actual_rpm[i] = wheel_fb[i].speed_rpm;
        if (w_ok != 0u)
        {
            online_mask |= (uint8_t)(1u << i);
        }
        else if (CHASSIS_REQUIRE_ALL_FEEDBACK != 0u)
        {
            safe = 0u;
        }
    }
    app->fb.wheel_online_mask = online_mask;

    if (safe == 0u)
    {
        app->plan_vx_pct = 0.0f;
        app->plan_vy_pct = 0.0f;
        app->plan_vw_pct = 0.0f;
        app->heading_ready = 0u;
        app->was_turning = 0u;
        app->heading_wait_settle = 0u;
        app->heading_vw_out = 0.0f;
        app->fb.heading_locked = 0u;
        pid_reset(&app->yaw_pid);
        for (i = 0u; i < 4u; i++)
        {
            app->fb.wheel_target_rpm[i] = 0.0f;
            app->fb.wheel_current[i] = 0;
            pid_reset(&app->wheel_pid[i]);
        }
        return;
    }

    /* 1. 平移与旋转独立斜坡规划 */
    app->plan_vx_pct = ramp_axis_step(cmd->vx_pct, app->plan_vx_pct, CHASSIS_RAMP_XY_INC, CHASSIS_RAMP_XY_DEC);
    app->plan_vy_pct = ramp_axis_step(cmd->vy_pct, app->plan_vy_pct, CHASSIS_RAMP_XY_INC, CHASSIS_RAMP_XY_DEC);
    app->plan_vw_pct = ramp_axis_step(cmd->vw_pct, app->plan_vw_pct, CHASSIS_RAMP_W_INC, CHASSIS_RAMP_W_DEC);

    /* 2. 柔顺直行锁头（防松杆回弹 + 软死区比例 + 真角速度阻尼 + 斜坡限幅 + 车速滑块增益补偿） */
    heading_locked = chassis_eval_heading_hold(app, cmd, imu, now_ms);
    app->fb.heading_locked = heading_locked;

    world_vx = app->plan_vx_pct * CHASSIS_MID_SPEED_GAIN * 0.01f;
    world_vy = app->plan_vy_pct * CHASSIS_MID_SPEED_GAIN * 0.01f;
    if (heading_locked != 0u)
    {
        float err_rad = chassis_wrap_rad((app->target_yaw_deg - app->current_yaw_deg) * CHASSIS_DEG_TO_RAD);
        float db_rad = CHASSIS_YAW_DEADBAND_DEG * CHASSIS_DEG_TO_RAD;
        float eff_err_rad = 0.0f;
        float gyro_z_radps = imu->gyro_z_dps * CHASSIS_DEG_TO_RAD;
        float target_vw;
        float eff_scale;

        if (err_rad > db_rad)
        {
            eff_err_rad = err_rad - db_rad;
        }
        else if (err_rad < -db_rad)
        {
            eff_err_rad = err_rad + db_rad;
        }

        target_vw = CHASSIS_YAW_KP * eff_err_rad - CHASSIS_YAW_KD_GYRO * gyro_z_radps;
        LimitMax(&target_vw, CHASSIS_YAW_MAX_VW);
        app->heading_vw_out = ramp_axis_step(target_vw,
                                             app->heading_vw_out,
                                             CHASSIS_YAW_VW_SLEW_PER_STEP,
                                             CHASSIS_YAW_VW_SLEW_PER_STEP);

        /* 车速滑块补偿：默认 50% 档位补偿系数=1.0，全速不发冲、低速不发软 */
        eff_scale = cmd->speed_scale;
        if (eff_scale < 0.25f)
        {
            eff_scale = 0.25f;
        }
        else if (eff_scale > 1.0f)
        {
            eff_scale = 1.0f;
        }
        world_vw = app->heading_vw_out * (0.5f / eff_scale);
        app->yaw_pid.err[0] = err_rad;
        app->yaw_pid.output = app->heading_vw_out;
    }
    else
    {
        world_vw = app->plan_vw_pct * CHASSIS_MID_ROTATION_GAIN * 0.01f;
    }

    /* 3. 平移坐标系变换：默认车体系固定 180°（前推永远=车头）；开启无头模式才用实时航向 */
#if (CHASSIS_FIELD_ORIENTED_ENABLE != 0u)
    yaw_rad = -app->current_yaw_deg * CHASSIS_DEG_TO_RAD;
#else
    yaw_rad = -180.0f * CHASSIS_DEG_TO_RAD;
#endif
    cos_y = cosf(yaw_rad);
    sin_y = sinf(yaw_rad);
    rob_vx = cos_y * world_vx + sin_y * world_vy;
    rob_vy = -sin_y * world_vx + cos_y * world_vy;
    rob_vw = world_vw;

    /* 4. X 型麦轮逆解 [LF, RF, RB, LB] */
    lx = app->chassis_radius_m * sinf(CHASSIS_THETA_DEG * CHASSIS_DEG_TO_RAD);
    ly = app->chassis_radius_m * cosf(CHASSIS_THETA_DEG * CHASSIS_DEG_TO_RAD);
    w_term = CHASSIS_ROTATION_GAIN * rob_vw * (lx + ly);

    wheel_mps[0] = rob_vx - rob_vy - w_term; /* LF */
    wheel_mps[1] = rob_vx + rob_vy + w_term; /* RF */
    wheel_mps[2] = rob_vx - rob_vy + w_term; /* RB */
    wheel_mps[3] = rob_vx + rob_vy - w_term; /* LB */

    /* 5. 四轮速度闭环 + 按真实 CAN ID 填入 0x200 槽位 [0..3] */
    for (i = 0u; i < 4u; i++)
    {
        uint8_t slot = (uint8_t)(k_wheel_ids[i] - 1u);
        if ((online_mask & (1u << i)) != 0u)
        {
            float rpm = (wheel_mps[i] / app->wheel_radius_m) * (60.0f / CHASSIS_TWO_PI);
            float target_rpm = rpm * CHASSIS_WHEEL_SPEED_SCALE * cmd->speed_scale * k_wheel_dir[i];
            float cur;
            if (!isfinite(target_rpm))
            {
                target_rpm = 0.0f;
                pid_reset(&app->wheel_pid[i]);
                cur = 0.0f;
            }
            else
            {
                cur = pid_calc(&app->wheel_pid[i], target_rpm, (float)wheel_fb[i].speed_rpm);
                LimitMax(&cur, CHASSIS_CURRENT_LIMIT);
            }
            app->fb.wheel_target_rpm[i] = target_rpm;
            app->fb.wheel_current[i] = (int16_t)cur;
            if (slot < 4u)
            {
                out_can_slots[slot] = (int16_t)cur;
            }
        }
        else
        {
            app->fb.wheel_target_rpm[i] = 0.0f;
            app->fb.wheel_current[i] = 0;
            pid_reset(&app->wheel_pid[i]);
        }
    }
}
