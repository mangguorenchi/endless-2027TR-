#include "gripper.h"
#include "config.h"
#include "main.h"
#include "cmsis_os.h"
#include "fdcan_it.h"
#include "DJI_C620.h"
#include "FreeRTOS.h"
#include "task.h"
#include "gpio.h"

#include <math.h>

extern DJI_C620_HandleTypeDef test_3508;


volatile Gripper_State_t gripper_state = GRIP_OPENING;
volatile uint8_t gripper_fault = 0u;
volatile uint8_t grip_request = 0u;
volatile int16_t gripper_current_command = 0;
volatile int16_t gripper_output = 0;

static uint32_t boot_tick;
static uint32_t move_tick;
static uint32_t contact_tick;
static uint32_t key_changed_tick;
static uint8_t key_last_level;
static uint8_t key_ready; /* 稳定松开后才允许触发，防止上电按住误夹紧 */
static volatile uint32_t feedback_tick;
static volatile uint32_t feedback_frames;
static uint16_t previous_angle;
static volatile int32_t encoder_total;
static int32_t contact_encoder;
static volatile int16_t feedback_rpm;
static volatile int16_t feedback_current;
static float filtered_current;
static uint8_t feedback_seen;

/* 按用户确认保留在应用文件内：完整复刻队友 PID，不改变底盘公共算法。 */
static float pid_integral;
static float pid_pre_error;

volatile Lift_State_t lift_state = LIFT_WAITING;
volatile uint8_t lift_fault;
volatile int16_t lift_output;
static volatile Gripper_Feedback_t lift_feedback;
static uint16_t lift_previous_angle;
static uint32_t lift_boot_tick;
static uint32_t lift_move_tick;
static uint32_t lift_contact_tick;
static int32_t lift_contact_encoder;
static float lift_filtered_current;
static float lift_integral;
static float lift_pre_error;
volatile int32_t lift_target_encoder;
volatile Grab_State_t grab_state = GRAB_IDLE;
static volatile uint8_t grab_request; /* 1 夹块，2 张开下降，3 夹球，4 只夹紧 */
static int32_t lift_home_encoder;
static uint8_t lift_home_valid;
static uint8_t lift_settling;
static uint32_t lift_settle_tick;
static volatile int8_t lift_jog_dir; /* 滑块点动方向：-1 向下，0 停止保持，+1 向上 */
static uint8_t lift_jog_active;



static int16_t Lift_ControlSpeed(float target_rpm, const Gripper_Feedback_t *f, float limit)
{
    const float kp = (lift_jog_active != 0u) ? LIFT_JOG_PID_KP : GRIP_PID_KP;
    const float ki = (lift_jog_active != 0u) ? LIFT_JOG_PID_KI : GRIP_PID_KI;
    float error = (target_rpm - f->rpm) * GRIP_PI / 30.0f;
    float previous_integral = lift_integral;
    float integral_limit = GRIP_INTEGRAL_LIMIT_RATIO * limit / ki;
    float output;
    int32_t change;
    if (lift_integral > integral_limit) { lift_integral = integral_limit; }
    if (lift_integral < -integral_limit) { lift_integral = -integral_limit; }
    lift_integral += GRIP_CONTROL_PERIOD_S * error;
    output = kp * error + ki * lift_integral +
             GRIP_PID_KD * (error - lift_pre_error) / GRIP_CONTROL_PERIOD_S;
    lift_pre_error = error;
    if (output > limit) { output = limit; }
    if (output < -limit) { output = -limit; }
    if ((output >= limit && error > 0.0f) || (output <= -limit && error < 0.0f))
    { lift_integral = previous_integral; }
    change = (int32_t)output - lift_output;
    if (change > GRIP_CURRENT_RAMP_STEP) { change = GRIP_CURRENT_RAMP_STEP; }
    if (change < -GRIP_CURRENT_RAMP_STEP) { change = -GRIP_CURRENT_RAMP_STEP; }
    lift_output = (int16_t)(lift_output + change);
    return lift_output;
}



static void Lift_BeginHome(uint32_t now, const Gripper_Feedback_t *f)
{
    lift_state = LIFT_HOMING;
    lift_move_tick = now;
    lift_contact_tick = now;
    lift_contact_encoder = f->encoder;
    lift_filtered_current = 0.0f;
    lift_integral = 0.0f;
    lift_pre_error = 0.0f;
    lift_home_valid = 0u;
}

static void Lift_Init(uint32_t now)
{
    const Gripper_Feedback_t empty = {0};
    lift_feedback = empty;
    lift_previous_angle = 0u;
    lift_boot_tick = now;
    lift_move_tick = now;
    lift_contact_tick = now;
    lift_contact_encoder = 0;
    lift_filtered_current = 0.0f;
    lift_integral = 0.0f;
    lift_pre_error = 0.0f;
    lift_fault = 0u;
    lift_output = 0;
    lift_state = LIFT_WAITING;
    lift_home_encoder = 0;
    lift_target_encoder = 0;
    lift_home_valid = 0u;
    lift_settling = 0u;
    lift_jog_dir = 0;
    lift_jog_active = 0u;
    grab_request = 0u;
    grab_state = GRAB_IDLE;
}

void Lift_OnFeedback(uint16_t angle, int16_t rpm, int16_t current, uint32_t now)
{
    int32_t delta = (int32_t)angle - lift_previous_angle;
    if (lift_feedback.frames != 0u)
    {
        if (delta > 4096) { delta -= 8192; }
        else if (delta < -4096) { delta += 8192; }
        lift_feedback.encoder += delta;
    }
    lift_previous_angle = angle;
    lift_feedback.rpm = rpm;
    lift_feedback.current = current;
    lift_feedback.last_tick = now;
    lift_feedback.frames++;
}

void Lift_ReadFeedback(Gripper_Feedback_t *feedback)
{
    uint32_t irq;
    if (feedback == NULL) { return; }
    irq = __get_PRIMASK();
    __disable_irq();
    *feedback = lift_feedback;
    __set_PRIMASK(irq);
}

static int16_t Lift_StopWithFault(uint8_t fault)
{
    lift_state = LIFT_FAULT;
    lift_fault = fault;
    lift_output = 0;
    lift_integral = 0.0f;
    return 0;
}

/** @brief 减速箱输出轴圈数换算成转子编码器计数。
 * @param turns 输出轴圈数，正负只表示方向。
 * @return 对应的转子编码器计数，按减速比四舍五入。
 */
static int32_t Lift_OutputTurnsToCounts(int32_t turns)
{
    return (int32_t)(((int64_t)turns * LIFT_COUNTS_PER_TURN * LIFT_GEAR_RATIO_NUM +
        LIFT_GEAR_RATIO_DEN / 2) / LIFT_GEAR_RATIO_DEN);
}

/** @brief 微调目标跟随实际位置，限制目标超前量，避免负载卡住时累计未执行行程。 */
static void Lift_JogAdvance(const Gripper_Feedback_t *f)
{
    int32_t max_travel = Lift_OutputTurnsToCounts(LIFT_BALL_TURNS);
    int32_t height = -LIFT_HOME_DIRECTION * (f->encoder - lift_home_encoder);
    int32_t lead = (int32_t)(LIFT_JOG_RPM / LIFT_POSITION_KP_RPM * LIFT_COUNTS_PER_TURN);
    height += (lift_jog_dir > 0) ? lead : -lead;
    if (height < 0) { height = 0; }
    if (height > max_travel) { height = max_travel; }
    lift_target_encoder = lift_home_encoder - LIFT_HOME_DIRECTION * height;
    lift_state = LIFT_HOLDING;
    lift_settling = 0u;
    lift_jog_active = 1u;
    if (grab_state != GRAB_CLAMPING) { grab_state = GRAB_HOLDING; }
}
/** @brief 抬升归零、位置运动和保持控制，归零触底后零电流，故障锁存到复位。 */
int16_t Lift_Update(uint32_t now, const Gripper_Feedback_t *f)
{
    int32_t travel;
    if (lift_state == LIFT_FAULT) { return 0; }
    if (f == NULL) { return Lift_StopWithFault(4u); }
    if (LIFT_HOME_DIRECTION != 1 && LIFT_HOME_DIRECTION != -1)
    { return Lift_StopWithFault(5u); }
    if (f->frames == 0u)
    {
        if ((uint32_t)(now - lift_boot_tick) >= LIFT_WAIT_RX_MS)
        { return Lift_StopWithFault(1u); }
        return 0;
    }
    if ((uint32_t)(now - f->last_tick) > LIFT_RX_TIMEOUT_MS)
    { return Lift_StopWithFault(2u); }
    /* 归零完成后可微调预设高度；下降复位期间不允许滑块抢占。 */
    if (lift_jog_dir != 0 && lift_home_valid != 0u && grab_state != GRAB_RETURNING &&
        (lift_state == LIFT_HOMED || lift_state == LIFT_RAISING || lift_state == LIFT_HOLDING))
    { Lift_JogAdvance(f); }
    else if (lift_jog_active != 0u)
    {
        lift_jog_active = 0u;
        lift_target_encoder = f->encoder;
        lift_state = LIFT_HOLDING;
        lift_settling = 0u;
        lift_pre_error = -f->rpm * GRIP_PI / 30.0f;
    }
    if (lift_state == LIFT_HOMED) { return 0; }
    if (lift_state == LIFT_RAISING || lift_state == LIFT_HOLDING)
    {
        float target_rpm = ((float)lift_target_encoder - (float)f->encoder) /
            LIFT_COUNTS_PER_TURN * LIFT_POSITION_KP_RPM;
        if (lift_state == LIFT_RAISING)
        {
            if (fabsf((float)lift_target_encoder - (float)f->encoder) <= LIFT_POSITION_TOL_COUNTS &&
                f->rpm <= LIFT_STILL_RPM && f->rpm >= -LIFT_STILL_RPM)
            {
                if (lift_settling == 0u)
                { lift_settling = 1u; lift_settle_tick = now; }
                if ((uint32_t)(now - lift_settle_tick) >= LIFT_POSITION_SETTLE_MS)
                { lift_state = LIFT_HOLDING; }
            }
            else { lift_settling = 0u; }
        }
        if (lift_state == LIFT_HOLDING)
        { target_rpm = ((float)lift_target_encoder - (float)f->encoder) / LIFT_COUNTS_PER_TURN * LIFT_POSITION_KP_RPM; }
        if (target_rpm > LIFT_MOVE_RPM) { target_rpm = LIFT_MOVE_RPM; }
        if (target_rpm < -LIFT_MOVE_RPM) { target_rpm = -LIFT_MOVE_RPM; }
        if (lift_jog_active != 0u)
        {
            if (target_rpm > LIFT_JOG_RPM) { target_rpm = LIFT_JOG_RPM; }
            if (target_rpm < -LIFT_JOG_RPM) { target_rpm = -LIFT_JOG_RPM; }
        }
        return Lift_ControlSpeed(target_rpm, f,
            (lift_jog_active != 0u) ? LIFT_JOG_CURRENT : LIFT_POSITION_CURRENT);
    }
    if (lift_state == LIFT_WAITING)
    {
        Lift_BeginHome(now, f);
    }
    if ((uint32_t)(now - lift_move_tick) >= LIFT_HOME_TIMEOUT_MS)
    { return Lift_StopWithFault(3u); }
    lift_filtered_current += GRIP_CURRENT_FILTER_ALPHA *
        ((float)(LIFT_HOME_DIRECTION * f->current) - lift_filtered_current);
    travel = f->encoder - lift_contact_encoder;
    if ((uint32_t)(now - lift_move_tick) < LIFT_START_IGNORE_MS ||
        lift_filtered_current < LIFT_STOP_CURRENT_RATIO * LIFT_HOME_CURRENT ||
        f->rpm > LIFT_STILL_RPM || f->rpm < -LIFT_STILL_RPM ||
        travel > LIFT_STILL_COUNTS || travel < -LIFT_STILL_COUNTS)
    {
        lift_contact_tick = now;
        lift_contact_encoder = f->encoder;
    }
    if ((uint32_t)(now - lift_contact_tick) >= LIFT_CONTACT_MS)
    {
        lift_state = LIFT_HOMED;
        lift_output = 0;
        lift_integral = 0.0f;
        lift_home_encoder = f->encoder;
        lift_target_encoder = f->encoder;
        lift_home_valid = 1u;
        return 0;
    }
    return Lift_ControlSpeed((float)LIFT_HOME_DIRECTION * LIFT_HOME_RPM, f, LIFT_HOME_CURRENT);
}

/** @brief 复刻队友速度 PID，积分先限幅再累计，保持原计算顺序。
 * @param target 目标转速，rad/s。
 * @param now 实际转速，rad/s。
 * @param out_max 电流输出幅值上限，C620 原始计数。
 * @return 带方向的电流指令，范围为正负 out_max。 */
static float Gripper_PID_Update(float target, float now, float out_max)
{
    const float kp = GRIP_PID_KP;
    const float ki = GRIP_PID_KI;
    const float kd = GRIP_PID_KD;
    const float dt = GRIP_CONTROL_PERIOD_S;
    /* 输入沿用 rad/s；使用误差微分，不能换成测量微分，否则换向响应会改变。 */
    float error = target - now;
    float p_out = kp * error;
    float d_out = kd * (error - pid_pre_error) / dt;
    float i_limit = (GRIP_INTEGRAL_LIMIT_RATIO * out_max) / ki;
    float previous_integral = pid_integral;
    float output;

    if (pid_integral > i_limit)
    {
        pid_integral = i_limit;
    }
    if (pid_integral < -i_limit)
    {
        pid_integral = -i_limit;
    }
    pid_integral += dt * error;

    output = p_out + ki * pid_integral + d_out;
    if (output > out_max)
    {
        output = out_max;
    }
    else if (output < -out_max)
    {
        output = -out_max;
    }

    pid_pre_error = error;
    if ((output >= out_max && error > 0.0f) ||
        (output <= -out_max && error < 0.0f))
    {
        /* 饱和且误差继续推动同方向时，恢复本轮积分，避免持续积累。 */
        pid_integral = previous_integral;
    }
    return output;
}

/** @brief 开始张开或夹紧，仅清积分，保留微分历史以保持队友换向行为。
 * @param state 新动作状态。 @param now 当前时间，ms。
 * @param encoder 当前累计编码器计数。 */
static void Gripper_BeginMove(Gripper_State_t state, uint32_t now, int32_t encoder)
{
    gripper_state = state;
    move_tick = now;
    contact_tick = now;
    contact_encoder = encoder;
    filtered_current = 0.0f;
    pid_integral = 0.0f;
}

/** @brief 故障锁存并立即清零输出，不经过缓慢减流。
 * @param fault 故障编号，见头文件。 @return 始终返回零电流。 */
static int16_t Gripper_StopWithFault(uint8_t fault)
{
    gripper_fault = fault;
    gripper_state = GRIP_FAULT;
    gripper_current_command = 0;
    gripper_output = 0;
    return 0;
}

/** @brief 同时根据电流、低转速及位移判断持续受阻，避免将启动误判为止挡。
 * @param now 当前时间，ms。 @param f 已判空的反馈快照。
 * @return 1 表示张开触及止挡，0 表示继续运动。 */
static uint8_t Gripper_OpeningAtStop(uint32_t now, const Gripper_Feedback_t *f)
{
    filtered_current += GRIP_CURRENT_FILTER_ALPHA * ((float)(-GRIP_DIRECTION * f->current) - filtered_current);
    {
        int32_t travel = f->encoder - contact_encoder;
        if ((uint32_t)(now - move_tick) < GRIP_START_IGNORE_MS ||
            filtered_current < GRIP_STOP_CURRENT_RATIO * GRIP_OPEN_CURRENT ||
            f->rpm > GRIP_STILL_RPM || f->rpm < -GRIP_STILL_RPM ||
            travel > GRIP_STILL_COUNTS || travel < -GRIP_STILL_COUNTS)
        {
            contact_tick = now;
            contact_encoder = f->encoder;
        }
    }
    return (uint8_t)((uint32_t)(now - contact_tick) >= GRIP_CONTACT_MS);
}

/** @brief 根据电流、低转速和位移判断夹紧端止挡。
 * @param now 当前时间，ms。 @param f 已判空的反馈快照。
 * @return 1 表示夹紧触及止挡，0 表示继续运动。 */
static uint8_t Gripper_ClosingAtStop(uint32_t now, const Gripper_Feedback_t *f)
{
    filtered_current += GRIP_CURRENT_FILTER_ALPHA *
                        ((float)(GRIP_DIRECTION * f->current) - filtered_current);
    {
        int32_t travel = f->encoder - contact_encoder;
        if ((uint32_t)(now - move_tick) < GRIP_START_IGNORE_MS ||
            filtered_current < GRIP_STOP_CURRENT_RATIO * GRIP_CURRENT ||
            f->rpm > GRIP_STILL_RPM || f->rpm < -GRIP_STILL_RPM ||
            travel > GRIP_STILL_COUNTS || travel < -GRIP_STILL_COUNTS)
        {
            contact_tick = now;
            contact_encoder = f->encoder;
        }
    }
    return (uint8_t)((uint32_t)(now - contact_tick) >= GRIP_CONTACT_MS);
}

/** @brief 初始化为零输出；首次有效反馈到达后执行自动张开。
 * @param now 当前时间，ms。 @note 在启用夹爪接收中断和任务之前调用。 */
void Gripper_Init(uint32_t now)
{
    Lift_Init(now);
    boot_tick = now;
    key_changed_tick = now;
    key_last_level = 1u;
    key_ready = 0u;
    feedback_tick = now;
    feedback_frames = 0u;
    previous_angle = 0u;
    encoder_total = 0;
    feedback_rpm = 0;
    feedback_current = 0;
    feedback_seen = 0u;
    gripper_fault = 0u;
    grip_request = 0u;
    gripper_current_command = 0;
    gripper_output = 0;
    pid_pre_error = 0.0f;
    Gripper_BeginMove(GRIP_OPENING, now, 0);
}

/** @brief 接收回调更新反馈，处理 8192 计数编码器的跨圈差值。
 * @param angle 单圈角度计数，0～8191。 @param rpm 转子转速，rpm。
 * @param current 带方向电流，C620 原始计数。 @param now 接收时间，ms。 */
void Gripper_OnFeedback(uint16_t angle, int16_t rpm, int16_t current, uint32_t now)
{
    int32_t delta = (int32_t)angle - (int32_t)previous_angle;
    if (feedback_frames != 0u)
    {
        if (delta > 4096)
        {
            delta -= 8192;
        }
        if (delta < -4096)
        {
            delta += 8192;
        }
        encoder_total += delta;
    }
    previous_angle = angle;
    feedback_rpm = rpm;
    feedback_current = current;
    feedback_tick = now;
    feedback_frames++;
}

/** @brief 在短临界区中获取完整反馈快照，避免中断更新导致字段不一致。
 * @param feedback 输出地址，为空时不执行。 */
void Gripper_ReadFeedback(Gripper_Feedback_t *feedback)
{
    uint32_t irq;
    if (feedback == NULL)
    {
        return;
    }
    irq = __get_PRIMASK();
    __disable_irq();
    feedback->rpm = feedback_rpm;
    feedback->current = feedback_current;
    feedback->encoder = encoder_total;
    feedback->last_tick = feedback_tick;
    feedback->frames = feedback_frames;
    if (irq == 0u)
    {
        __enable_irq();
    }
}

/** @brief 根据当前动作计算速度环输出并限制每周期电流变化。
 * @param f 已判空的反馈，转速为 rpm。 @return 带方向电流原始计数。 */
static int16_t Gripper_ControlCurrent(const Gripper_Feedback_t *f)
{
    float target;
    float limit;
    float output;
    target = (gripper_state == GRIP_OPENING) ?
             (float)(-GRIP_DIRECTION) * GRIP_OPEN_RPM :
             (float)GRIP_DIRECTION * GRIP_CLOSE_RPM;
    limit = (gripper_state == GRIP_OPENING) ? GRIP_OPEN_CURRENT : GRIP_CURRENT;
    output = Gripper_PID_Update(target * GRIP_PI / 30.0f,
                               f->rpm * GRIP_PI / 30.0f, limit);
    gripper_current_command = (int16_t)fabsf(output);
    {
        int32_t change = (int32_t)output - gripper_output;
        if (change > GRIP_CURRENT_RAMP_STEP)
        {
            change = GRIP_CURRENT_RAMP_STEP;
        }
        if (change < -GRIP_CURRENT_RAMP_STEP)
        {
            change = -GRIP_CURRENT_RAMP_STEP;
        }
        gripper_output = (int16_t)(gripper_output + change);
    }
    return gripper_output;
}

/** @brief 执行一轮夹爪状态机、速度 PID 和电流斜坡。
 * @param now 当前时间，ms。 @param f 同一时刻的反馈快照。
 * @return 带方向电流，原始计数；故障或待机返回 0。
 * @note 必须每 1 ms 调用；夹紧持续保持，张开指令可解除。 */
int16_t Gripper_Update(uint32_t now, const Gripper_Feedback_t *f)
{


    if (f == NULL)
    {
        return Gripper_StopWithFault(4u);
    }
    if (gripper_state == GRIP_FAULT)
    {
        return Gripper_StopWithFault(gripper_fault);
    }
    if (f->frames == 0u)
    {
        if ((uint32_t)(now - boot_tick) >= GRIP_WAIT_RX_MS)
        {
            return Gripper_StopWithFault(1u);
        }
        gripper_current_command = 0;
        gripper_output = 0;
        return 0;
    }
    if ((uint32_t)(now - f->last_tick) > GRIP_RX_TIMEOUT_MS)
    {
        return Gripper_StopWithFault(2u);
    }
    if (!feedback_seen)
    {
        feedback_seen = 1u;
        Gripper_BeginMove(GRIP_OPENING, now, f->encoder);
    }

    if (grip_request != 0u)
    {
        uint8_t request = grip_request;
        grip_request = 0u;
        if (request == 1u &&
            (gripper_state == GRIP_OPENING || gripper_state == GRIP_OPENED))
        {
            Gripper_BeginMove(GRIP_CLOSING, now, f->encoder);
        }
        else if (request == 2u &&
                 (gripper_state == GRIP_CLOSING || gripper_state == GRIP_CLOSED))
        {
            Gripper_BeginMove(GRIP_OPENING, now, f->encoder);
        }
    }
    if (gripper_state == GRIP_OPENING && (uint32_t)(now - move_tick) >= GRIP_OPEN_TIMEOUT_MS)
    {
        return Gripper_StopWithFault(3u);
    }
    if (gripper_state == GRIP_OPENING && Gripper_OpeningAtStop(now, f))
    {
        pid_integral = 0.0f;
        gripper_state = GRIP_OPENED;
    }
    if (gripper_state == GRIP_CLOSING && Gripper_ClosingAtStop(now, f))
    {
        pid_integral = 0.0f;
        gripper_state = GRIP_CLOSED;
    }
    if (gripper_state == GRIP_CLOSED)
    {
        /* 夹紧到止挡后继续输出夹紧电流，保持机构压紧。 */
        return Gripper_ControlCurrent(f);
    }
    if (gripper_state == GRIP_OPENED || gripper_state == GRIP_FAULT)
    {
        gripper_current_command = 0;
        gripper_output = 0;
        return 0;
    }

    return Gripper_ControlCurrent(f);
}

/** @brief 提交夹块请求，抬升输出轴 2 转，持续位置控制，不自动夹紧。 */
void Gripper_RequestClose(void)
{
    grab_request = 1u;
}

/** @brief 提交张开并下降到底请求，取消尚未执行的夹取。 */
void Gripper_RequestOpen(void)
{
    grab_request = 2u;
}

void Gripper_RequestBall(void)
{
    grab_request = 3u;
}

void Gripper_RequestClamp(void)
{
    grab_request = 4u;
}

/** @brief 记录滑块点动方向，0 表示停止并原地位置保持。 */
void Lift_JogSet(int8_t direction)
{
    if (direction > 0) { lift_jog_dir = 1; }
    else if (direction < 0) { lift_jog_dir = -1; }
    else { lift_jog_dir = 0; }
}

/** @brief 夹块输出轴 2 转，夹球输出轴 5 转减转子 4 转；持续锁位，仅 0F 夹紧。 */
void GripperLift_Update(uint32_t now, const Gripper_Feedback_t *grip, const Gripper_Feedback_t *lift)
{
    uint8_t request;
    int16_t grip_current, lift_current;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    request = grab_request;
    grab_request = 0u;
    __set_PRIMASK(irq);
    /* 任何夹取请求都取消点动，避免手动点动与联动流程抢同一根抬升轴。 */
    if (request != 0u) { lift_jog_dir = 0; }
    /* 先检查反馈和故障；请求不能绕过反馈保护或重启故障轴。 */
    grip_current = Gripper_Update(now, grip);
    lift_current = Lift_Update(now, lift);
    if (gripper_fault != 0u || lift_fault != 0u)
    {
        grab_state = GRAB_FAULT;
        grip_request = 0u;
        grip_current = Gripper_StopWithFault(gripper_fault != 0u ? gripper_fault : 5u);
        lift_current = Lift_StopWithFault(lift_fault != 0u ? lift_fault : 7u);
    }
    else
    {
        if (request == 2u)
        {
            grab_state = GRAB_RETURNING;
            grip_request = 0u;
            if (grip != NULL && grip->frames != 0u &&
                gripper_state != GRIP_OPENING && gripper_state != GRIP_OPENED)
            { Gripper_BeginMove(GRIP_OPENING, now, grip->encoder); }
            if (lift != NULL && lift->frames != 0u && lift_state != LIFT_WAITING && lift_state != LIFT_HOMING)
            { Lift_BeginHome(now, lift); }
            /* 本周期即解除锁位，下一周期按下降目标执行。 */
            lift_current = 0;
            lift_output = 0;
            grip_current = 0;
            gripper_output = 0;
        }
        else if (request == 4u && grip != NULL && grip->frames != 0u &&
            (gripper_state == GRIP_OPENING || gripper_state == GRIP_OPENED))
        {
            Gripper_BeginMove(GRIP_CLOSING, now, grip->encoder);
            grab_state = GRAB_CLAMPING;
        }
        else if ((request == 1u || request == 3u) && lift_home_valid != 0u &&
            (lift_state == LIFT_HOMED || lift_state == LIFT_HOLDING) && gripper_state == GRIP_OPENED)
        {
            int32_t turns = (request == 3u) ? LIFT_BALL_TURNS : LIFT_BLOCK_TURNS;
            int32_t rotor_counts = Lift_OutputTurnsToCounts(turns);
            if (request == 3u)
            { rotor_counts -= LIFT_BALL_LOWER_ROTOR_TURNS * LIFT_COUNTS_PER_TURN; }
            lift_target_encoder = lift_home_encoder - LIFT_HOME_DIRECTION * rotor_counts;
            lift_state = LIFT_RAISING;
            lift_move_tick = now;
            lift_settling = 0u;
            lift_integral = 0.0f;
            lift_pre_error = 0.0f;
            grab_state = GRAB_LIFTING;
        }
        if (grab_state == GRAB_LIFTING && lift_state == LIFT_HOLDING)
        {
            grip_request = 0u;
            grab_state = GRAB_HOLDING;
        }
        if (grab_state == GRAB_RETURNING && (lift_state == LIFT_HOMED || lift_state == LIFT_HOLDING) && gripper_state == GRIP_OPENED)
        { grab_state = GRAB_IDLE; }
    }
    test_3508.target_current = grip_current;
    C620_GripperLift_Send(grip_current, lift_current);
}

/** @brief 对 PA15 用户按键消抖，长按只提交一次夹紧请求。
 * @param now 当前时间，ms。
 * @param pressed 按键电平，1 为按下，0 为松开。
 * @note 上电须先稳定松开；张开中按下也允许提前夹紧，与队友原流程一致。 */
void Gripper_KeyUpdate(uint32_t now, uint8_t pressed)
{
    if (pressed != key_last_level)
    {
        key_last_level = pressed;
        key_changed_tick = now;
    }
    if ((uint32_t)(now - key_changed_tick) < GRIP_KEY_DEBOUNCE_MS)
    {
        return;
    }
    if (pressed == 0u)
    {
        key_ready = 1u;
        return;
    }
    if (key_ready != 0u)
    {
        key_ready = 0u;
        Gripper_RequestClose();
    }
}

/** @brief 夹爪独立控制任务，固定周期读取反馈、计算并发送电流。
 * @param argument 保留参数，未使用。 @note 栈余量与调度抖动尚待实机验证。 */
void Gripper_Task(void *argument)
{
    Gripper_Feedback_t feedback;
    Gripper_Feedback_t lift_snapshot;
    TickType_t wake_tick = xTaskGetTickCount();
    (void)argument;
    for (;;)
    {
        /* 遥控 0B/0C/0D 提交夹球/夹块/张开下降，板载按键仍不绑定。 */
        Gripper_ReadFeedback(&feedback);
        Lift_ReadFeedback(&lift_snapshot);
        GripperLift_Update(HAL_GetTick(), &feedback, &lift_snapshot);
        vTaskDelayUntil(&wake_tick, pdMS_TO_TICKS(GRIP_CONTROL_PERIOD_MS));
    }
}
