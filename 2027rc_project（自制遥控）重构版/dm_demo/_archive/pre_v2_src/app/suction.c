#include "suction.h"
#include "remote_Rx.h"
#include "cmsis_os2.h"
#include <math.h>

/* 临时手动角度观察：1 为三轴持续失能，0 恢复原流程。 */
#define SUCTION_ANGLE_OBSERVE_MODE 0u

#define SUCTION_LEVER_MID    0u
#define SUCTION_LEVER_UP     1u
#define SUCTION_LEVER_DOWN   2u
#define SUCTION_BOOT_WAIT    0u /* 上电稳定等待中 */
#define SUCTION_BOOT_MOVING  1u /* 1 号使能归零中 */
#define SUCTION_BOOT_DONE    2u /* 自举成功，当前保持目标 */
#define SUCTION_BOOT_FAULT   3u /* 自举失败，复位后重试 */

DM4310_HandleTypeDef dm4310_motor[DM_MOTOR_NUM];
volatile Suction_Fault_Record_t suction_first_fault[DM_MOTOR_NUM];
volatile uint8_t suction_active;
volatile uint8_t suction_stage;
volatile uint8_t suction_fault[DM_MOTOR_NUM];
volatile uint8_t suction_online[DM_MOTOR_NUM];
volatile uint8_t suction_armed;
static float target_rad[DM_MOTOR_NUM];

static const float retract_rad[DM_MOTOR_NUM] = SUCTION_RETRACT_RAD;





volatile uint8_t suction_boot_phase;




volatile uint8_t suction_cal_enable;
volatile uint8_t suction_cal_save_request;
volatile uint8_t suction_cal_state;
volatile uint8_t suction_cal_save_result;
static uint8_t cal_was_enabled;
static uint8_t cal_received_enabled;
static uint32_t cal_enable_tick;
volatile uint8_t suction_single_phase;
static uint8_t single_started;
static uint8_t single_settling;
static uint32_t single_phase_tick;
static uint32_t single_settle_tick;
static volatile uint8_t remote_action[DM_MOTOR_NUM];
static volatile uint32_t remote_action_tick[DM_MOTOR_NUM];
static volatile int16_t motor3_pending_steps;
static uint8_t remote_moving[DM_MOTOR_NUM];
static uint32_t remote_move_tick[DM_MOTOR_NUM];
static uint8_t manual_started[DM_MOTOR_NUM];
static uint8_t manual_enabled[DM_MOTOR_NUM];
static uint8_t manual_captured[DM_MOTOR_NUM];

static uint8_t manual_boot_started;
static uint32_t manual_boot_tick;
static uint8_t manual_home_started[2];
static uint32_t manual_home_tick[2];
static uint8_t manual_home_done[2];
static uint8_t manual_home_settling[2];
static uint32_t manual_home_settle_tick[2];


/** @brief 初始化句柄、量程和拨杆状态，不启动总线、不使能电机。 */
void Suction_Init(void)
{
    const uint8_t ids[DM_MOTOR_NUM] = {DM_ID_1, DM_ID_2, DM_ID_3};
    motor3_pending_steps = 0;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    {
        remote_action[i] = 0u;
        remote_action_tick[i] = 0u;
        remote_moving[i] = 0u;
        remote_move_tick[i] = 0u;
        manual_started[i] = 0u;
        manual_enabled[i] = 0u;
        manual_captured[i] = 0u;
    }
    manual_boot_started = 0u;
    for (uint8_t i = 0u; i < 2u; i++)
    {
        manual_home_started[i] = 0u;
        manual_home_done[i] = 0u;
        manual_home_settling[i] = 0u;
    }
    suction_active = 0u;
    suction_stage = SUCTION_LEVER_MID;
    suction_armed = 0u;


    suction_boot_phase = SUCTION_BOOT_WAIT;




    suction_cal_enable = 0u;
    suction_cal_save_request = 0u;
    suction_cal_state = 1u;
    suction_cal_save_result = 0u;
    cal_was_enabled = 0u;
    cal_received_enabled = 0u;
    cal_enable_tick = 0u;
    suction_single_phase = 0u;
    single_started = 0u;
    single_settling = 0u;
    single_phase_tick = 0u;
    single_settle_tick = 0u;
    for (uint8_t i = 0; i < DM_MOTOR_NUM; i++)
    {
        const Suction_Fault_Record_t empty = {eSuction_Fault_None, 0u, 0u, 0u, 0u, 0u, 0u};
        suction_first_fault[i] = empty;
        target_rad[i] = retract_rad[i];
        suction_fault[i] = 0u;
        suction_online[i] = 0u;


        DM4310_Init(&dm4310_motor[i], &hfdcan2, ids[i]);
        dm4310_motor[i].angle_max_rad = DM_ANGLE_MAX_RAD;
        dm4310_motor[i].omega_max_radps = DM_OMEGA_MAX_RADPS;
        dm4310_motor[i].torque_max_nm = DM_TORQUE_MAX_NM;
        dm4310_motor[i].current_max_a = DM_CURRENT_MAX_A;
    }
    if (SUCTION_CALIBRATION_MODE != 0u)
    {
        DM4310_HandleTypeDef *motor = &dm4310_motor[SUCTION_CAL_MOTOR_INDEX];
        motor->angle_max_rad = SUCTION_CAL_PMAX_RAD;
        motor->omega_max_radps = SUCTION_CAL_VMAX_RADPS;
        motor->torque_max_nm = SUCTION_CAL_TMAX_NM;
        DM4310_Set_Mode(motor, (SUCTION_SINGLE_AUTO_MODE != 0u || SUCTION_PAIR_AUTO_MODE != 0u) ? eDM4310_ANGLE_OMEGA : eDM4310_MIT);
    }
}

/** @brief 消费一次存零请求，仅在失能且反馈有效时提交，不自动重试。
 * @param feedback 所选标定电机的反馈快照，空指针返回。
 * @note 返回结果 1 仅代表 CAN FIFO 提交成功；需人工重启并复核零点。 */
static void Calibration_Save(const DM4310_Feedback_t *feedback)
{
    if (feedback == NULL || suction_cal_save_request == 0u) { return; }
    suction_cal_save_request = 0u;
    if (suction_cal_enable != 0u || suction_cal_state != 0u || feedback->status != 0u)
    {
        suction_cal_save_result = 2u;
        return;
    }
    suction_cal_save_result = (DM4310_Save_Zero(&dm4310_motor[SUCTION_CAL_MOTOR_INDEX]) == HAL_OK) ? 1u : 3u;
}

/** @brief 单电机标定更新；无位置保持，禁止自动清错或故障后自动重启。
 * @param now_ms 当前时间，ms。
 * @note 非选中电机持续失能；选中电机启动前清退旧位置速度模式。 */
static void Calibration_Update(uint32_t now_ms)
{
    DM4310_HandleTypeDef *motor = &dm4310_motor[SUCTION_CAL_MOTOR_INDEX];
    DM4310_Feedback_t feedback;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    {
        if (i != SUCTION_CAL_MOTOR_INDEX) { (void)DM4310_Disable(&dm4310_motor[i]); }
    }
    DM4310_Get_Feedback(motor, &feedback);
    suction_online[SUCTION_CAL_MOTOR_INDEX] = (uint8_t)(feedback.initialized != 0u &&
        (uint32_t)(now_ms - feedback.last_rx_tick) <= DM_RX_TIMEOUT_MS);
    if (suction_cal_enable == 0u)
    {
        cal_was_enabled = 0u;
        cal_received_enabled = 0u;
        suction_cal_state = (suction_online[SUCTION_CAL_MOTOR_INDEX] != 0u && feedback.status == 0u) ? 0u : 1u;
        if (suction_cal_save_request == 0u || suction_cal_state != 0u)
        {
            DM4310_Set_Mode(motor, eDM4310_ANGLE_OMEGA);
            (void)DM4310_Disable(motor);
            DM4310_Set_Mode(motor, eDM4310_MIT);
            (void)DM4310_Disable(motor);
        }
    }
    else
    {
        if (cal_was_enabled == 0u) { cal_was_enabled = 1u; cal_enable_tick = now_ms; }
        if ((suction_online[SUCTION_CAL_MOTOR_INDEX] != 0u && feedback.status > 1u) ||
            (cal_received_enabled != 0u && (suction_online[SUCTION_CAL_MOTOR_INDEX] == 0u || feedback.status != 1u)) ||
            (cal_received_enabled == 0u && (uint32_t)(now_ms - cal_enable_tick) > DM_ENABLE_TIMEOUT_MS))
        {
            suction_cal_enable = 0u;
            suction_cal_state = 3u;
            (void)DM4310_Disable(motor);
        }
        else if (suction_online[SUCTION_CAL_MOTOR_INDEX] != 0u && feedback.status == 1u)
        {
            cal_received_enabled = 1u;
            suction_cal_state = 2u;
            (void)DM4310_MITMode(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
        else
        {
            suction_cal_state = 1u;
            /* 先排入零力矩目标，避免使能时沿用电机内部旧 MIT 目标。 */
            if (DM4310_MITMode(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f) == HAL_OK)
            {
                (void)DM4310_Enable(motor);
            }
        }
    }
    Calibration_Save(&feedback);
}

/** @brief 判断一条反馈快照是否在有效时间窗内。
 * @param feedback 反馈快照。
 * @param now_ms 当前 HAL 时间，ms。
 * @return 1：收到过反馈且未超时；0：否则。 */
static uint8_t Feedback_Online(const DM4310_Feedback_t *feedback, uint32_t now_ms)
{
    return (uint8_t)(feedback != NULL && feedback->initialized != 0u &&
        (uint32_t)(now_ms - feedback->last_rx_tick) <= DM_RX_TIMEOUT_MS);
}

/** @brief 切换单电机动作阶段并重置到位计时。
 * @param phase 新阶段，0～6。@param now_ms 当前时间，ms。 */
static void Single_Transition(uint8_t phase, uint32_t now_ms)
{
    suction_single_phase = phase;
    single_phase_tick = now_ms;
    single_settling = 0u;
}

/** @brief 连续位置到位判定，避免单帧经过目标便切换。
 * @param position_rad 当前反馈位置，rad。@param goal_rad 目标，rad。
 * @param now_ms 当前时间，ms。@return 1 到位稳定，0 未到位。 */
static uint8_t Single_Settled(float position_rad, float goal_rad, uint32_t now_ms)
{
    if (!isfinite(position_rad) || fabsf(position_rad - goal_rad) > SUCTION_SINGLE_TOL_RAD)
    {
        single_settling = 0u;
        return 0u;
    }
    if (single_settling == 0u) { single_settling = 1u; single_settle_tick = now_ms; }
    return (uint8_t)((uint32_t)(now_ms - single_settle_tick) >= SUCTION_SINGLE_SETTLE_MS);
}

/** @brief 更新往返目标并发送位置速度命令，发送失败锁定。
 * @param feedback 非空的电机反馈快照。@param now_ms 当前时间，ms。 */
static void Single_Move(const DM4310_Feedback_t *feedback, uint32_t now_ms)
{
    float goal_rad;
    if (feedback == NULL) { return; }
    goal_rad = (suction_single_phase <= 3u) ? SUCTION_SINGLE_TARGET_RAD : SUCTION_SINGLE_HOME_RAD;
    if ((suction_single_phase == 2u || suction_single_phase == 4u) &&
        (uint32_t)(now_ms - single_phase_tick) > SUCTION_SINGLE_TIMEOUT_MS)
    {
        Single_Transition(6u, now_ms);
        return;
    }
    if (suction_single_phase == 2u && Single_Settled(feedback->pos_rad, goal_rad, now_ms) != 0u)
    {
        Single_Transition(3u, now_ms);
    }
    else if (suction_single_phase == 3u && (uint32_t)(now_ms - single_phase_tick) >= SUCTION_SINGLE_HOLD_MS)
    {
        Single_Transition(4u, now_ms);
        goal_rad = SUCTION_SINGLE_HOME_RAD;
    }
    else if (suction_single_phase == 4u && Single_Settled(feedback->pos_rad, goal_rad, now_ms) != 0u)
    {
        Single_Transition(5u, now_ms);
    }
    if (DM4310_AngleOmegaMode(&dm4310_motor[SUCTION_CAL_MOTOR_INDEX], goal_rad,
                             SUCTION_SINGLE_SPEED_RADPS) != HAL_OK)
    {
        Single_Transition(6u, now_ms);
    }
}

/** @brief 1 号上电等待后自动执行一次去目标、停留、回零；故障锁定到复位。
 * @param now_ms 当前时间，ms。
 * @note 不使用遥控触发，其他达妙电机持续失能；无限等待启动反馈及使能确认。 */
static void Single_Update(uint32_t now_ms)
{
    DM4310_HandleTypeDef *motor = &dm4310_motor[SUCTION_CAL_MOTOR_INDEX];
    DM4310_Feedback_t feedback;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    {
        if (i != SUCTION_CAL_MOTOR_INDEX) { (void)DM4310_Disable(&dm4310_motor[i]); }
    }
    if (single_started == 0u) { single_started = 1u; single_phase_tick = now_ms; }
    DM4310_Get_Feedback(motor, &feedback);
    suction_online[SUCTION_CAL_MOTOR_INDEX] = Feedback_Online(&feedback, now_ms);
    if (suction_single_phase == 0u)
    {
        (void)DM4310_Disable(motor);
        if ((uint32_t)(now_ms - single_phase_tick) >= SUCTION_SINGLE_WAIT_MS) { Single_Transition(1u, now_ms); }
        return;
    }
    if (suction_single_phase == 1u)
    {
        if (suction_online[SUCTION_CAL_MOTOR_INDEX] != 0u && feedback.status == 1u) { Single_Transition(2u, now_ms); }
        else if (suction_online[SUCTION_CAL_MOTOR_INDEX] != 0u && feedback.status > 1u)
        { Single_Transition(6u, now_ms); }
        else
        {
            /* 先写入当前位置，避免使能后沿用历史位置目标。 */
            if (suction_online[SUCTION_CAL_MOTOR_INDEX] == 0u) { return; }
            if (DM4310_AngleOmegaMode(motor, feedback.pos_rad, SUCTION_SINGLE_SPEED_RADPS) != HAL_OK)
            { Single_Transition(6u, now_ms); }
            else if (DM4310_Enable(motor) != HAL_OK) { Single_Transition(6u, now_ms); }
            if (suction_single_phase == 6u) { (void)DM4310_Disable(motor); }
            return;
        }
    }
    if (suction_single_phase >= 2u && suction_single_phase <= 5u)
    {
        if (suction_online[SUCTION_CAL_MOTOR_INDEX] == 0u || feedback.status != 1u) { Single_Transition(6u, now_ms); }
        else { Single_Move(&feedback, now_ms); }
    }
    if (suction_single_phase == 6u) { (void)DM4310_Disable(motor); }
}

/** @brief 提交校验通过的 Remote 一次性动作，可在串口中断调用。
 * @param action 04/05：1 号回零/取块；07/08：2 号回零/取块；09/0A：3 号加/减 1.5 rad。
 * @return 无。@note 遥控模式待命时或自动流程完成后接收，故障轴拒绝请求；其他编号直接忽略。
 *       1、2 号保存最新请求，3 号累计相对步数；不发送 CAN、不等待锁。 */
void Suction_RequestRemoteAction(uint8_t action)
{
    uint8_t index;
    uint8_t request;
    uint32_t irq_state;
    switch (action)
    {
    case 0x04u: index = 0u; request = 1u; break;
    case 0x05u: index = 0u; request = 2u; break;
    case 0x07u: index = 1u; request = 1u; break;
    case 0x08u: index = 1u; request = 2u; break;
    case 0x09u: index = 2u; request = 1u; break;
    case 0x0au: index = 2u; request = 2u; break;
    default: return;
    }
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (SUCTION_ANGLE_OBSERVE_MODE == 0u && SUCTION_CALIBRATION_MODE == 0u && ((SUCTION_PAIR_AUTO_MODE != 0u && index < 2u && suction_single_phase == 5u) ||
        (SUCTION_PAIR_AUTO_MODE == 0u && SUCTION_SINGLE_AUTO_MODE == 0u && suction_armed != 0u &&
         index < DM_MOTOR_NUM && manual_enabled[index] != 0u && suction_fault[index] == 0u)))
    {
        remote_action_tick[index] = HAL_GetTick();
        if (index == 2u)
        {
            if (request == 1u && motor3_pending_steps < 16) { motor3_pending_steps++; }
            else if (request == 2u && motor3_pending_steps > -16) { motor3_pending_steps--; }
        }
        else { remote_action[index] = request; }
    }
    __set_PRIMASK(irq_state);
}

/** @brief 消费两轴动作请求并监控手动运动超时。
 * @param feedback 固定 2 元素，顺序为电机 1、2，位置单位 rad；空指针返回。
 * @param now_ms 当前 HAL 时间，ms。
 * @return 无。@note 过期请求丢弃；未收到新指令时持续保持最后位置目标。 */
static void Pair_RemoteUpdate(const DM4310_Feedback_t feedback[2], uint32_t now_ms)
{
    if (feedback == NULL) { return; }
    for (uint8_t i = 0u; i < 2u; i++)
    {
        uint8_t request;
        uint32_t stamp;
        uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        request = remote_action[i];
        stamp = remote_action_tick[i];
        remote_action[i] = 0u;
        __set_PRIMASK(irq_state);
        if (request != 0u && (uint32_t)(now_ms - stamp) <= CHASSIS_REMOTE_TIMEOUT_MS)
        {
            float goal = (request == 1u) ? SUCTION_SINGLE_HOME_RAD :
                         ((i == 0u) ? SUCTION_PICK_MOTOR1_RAD : SUCTION_PICK_MOTOR2_RAD);
            if (goal != target_rad[i])
            {
                target_rad[i] = goal;
                remote_moving[i] = 1u;
                remote_move_tick[i] = now_ms;
            }
        }
        if (fabsf(feedback[i].pos_rad - target_rad[i]) <= SUCTION_SINGLE_TOL_RAD)
        {
            remote_moving[i] = 0u;
        }
        if (remote_moving[i] != 0u && (uint32_t)(now_ms - remote_move_tick[i]) > SUCTION_SINGLE_TIMEOUT_MS)
        {
            Single_Transition(6u, now_ms);
        }
    }
}
/** @brief 向两台电机发送失能，同时清退历史 MIT 模式。
 * @note 不清除电机故障，不自动恢复；数组下标 0、1 对应 CAN_ID 1、2。 */
static void Pair_Disable(void)
{
    for (uint8_t i = 0u; i < 2u; i++)
    {
        DM4310_Set_Mode(&dm4310_motor[i], eDM4310_MIT);
        (void)DM4310_Disable(&dm4310_motor[i]);
        DM4310_Set_Mode(&dm4310_motor[i], eDM4310_ANGLE_OMEGA);
        (void)DM4310_Disable(&dm4310_motor[i]);
    }
}

/** @brief 同时刷新两台目标，两个关节均稳定到位才进入下一阶段。
 * @param feedback 固定 2 元素，顺序为电机 1、2。@param now_ms 当前时间，ms。
 * @note 同时开始发送目标，不保证两轴严格同时到达；不操作吸盘气路。
 *       完成阶段仍每 10 ms 续发位置目标，2 号保持配置的取块位置，不回零、不失能。 */
static void Pair_Move(const DM4310_Feedback_t feedback[2], uint32_t now_ms)
{
    float goals[2] = {SUCTION_PICK_MOTOR1_RAD, SUCTION_PICK_MOTOR2_RAD};
    float error_rad;
    if (feedback == NULL) { return; }
    if (suction_single_phase >= 4u) { goals[0] = SUCTION_SINGLE_HOME_RAD; }
    if (suction_single_phase == 5u)
    {
        Pair_RemoteUpdate(feedback, now_ms);
        if (suction_single_phase == 6u) { return; }
        goals[0] = target_rad[0];
        goals[1] = target_rad[1];
    }
    error_rad = fmaxf(fabsf(feedback[0].pos_rad - goals[0]), fabsf(feedback[1].pos_rad - goals[1]));
    if ((suction_single_phase == 2u || suction_single_phase == 4u) &&
        (uint32_t)(now_ms - single_phase_tick) > SUCTION_SINGLE_TIMEOUT_MS)
    {
        Single_Transition(6u, now_ms);
        return;
    }
    if ((suction_single_phase == 2u || suction_single_phase == 4u) && Single_Settled(error_rad, 0.0f, now_ms) != 0u)
    {
        if (suction_single_phase == 4u)
        {
            target_rad[0] = goals[0];
            target_rad[1] = goals[1];
        }
        Single_Transition((suction_single_phase == 2u) ? 3u : 5u, now_ms);
    }
    else if (suction_single_phase == 3u && (uint32_t)(now_ms - single_phase_tick) >= SUCTION_SINGLE_HOLD_MS)
    {
        Single_Transition(4u, now_ms);
        goals[0] = SUCTION_SINGLE_HOME_RAD;
    }
    for (uint8_t i = 0u; i < 2u; i++)
    {
        if (DM4310_AngleOmegaMode(&dm4310_motor[i], goals[i], SUCTION_SINGLE_SPEED_RADPS) != HAL_OK)
        {
            Single_Transition(6u, now_ms);
            return;
        }
    }
}

/** @brief 检查两轴启动反馈，先提交当前位置，再使能；任一异常锁定整组。
 * @param feedback 固定 2 元素，顺序为电机 1、2。@param now_ms 当前时间，ms。
 * @return 1 两台均已使能且反馈有效；0 等待或故障。 */
static uint8_t Pair_Enable(const DM4310_Feedback_t feedback[2], uint32_t now_ms)
{
    uint8_t ready = 1u;
    if (feedback == NULL) { return 0u; }
    for (uint8_t i = 0u; i < 2u; i++)
    {
        if (suction_online[i] == 0u) { ready = 0u; continue; }
        if (feedback[i].status > 1u) { Single_Transition(6u, now_ms); return 0u; }
        if (feedback[i].status == 0u)
        {
            ready = 0u;
            if (DM4310_AngleOmegaMode(&dm4310_motor[i], feedback[i].pos_rad, SUCTION_SINGLE_SPEED_RADPS) != HAL_OK ||
                DM4310_Enable(&dm4310_motor[i]) != HAL_OK)
            { Single_Transition(6u, now_ms); return 0u; }
        }
    }
    if (ready == 0u && (uint32_t)(now_ms - single_phase_tick) > DM_ENABLE_TIMEOUT_MS) { Single_Transition(6u, now_ms); }
    return ready;
}

/** @brief 电机 1、2 上电自动执行一次取块姿态、停留、1 号回零，3 号失能。
 * @param now_ms 当前时间，ms。
 * @note 任一参与轴失联、状态异常或发送失败时两轴均失能，复位才重试。 */
static void Pair_Update(uint32_t now_ms)
{
    DM4310_Feedback_t feedback[2];
    DM4310_Set_Mode(&dm4310_motor[2], eDM4310_ANGLE_OMEGA);
    (void)DM4310_Disable(&dm4310_motor[2]);
    if (single_started == 0u) { single_started = 1u; single_phase_tick = now_ms; }
    for (uint8_t i = 0u; i < 2u; i++)
    {
        DM4310_Get_Feedback(&dm4310_motor[i], &feedback[i]);
        suction_online[i] = Feedback_Online(&feedback[i], now_ms);
        if (!isfinite(feedback[i].pos_rad)) { Single_Transition(6u, now_ms); }
    }
    if (suction_single_phase == 0u)
    {
        Pair_Disable();
        if ((uint32_t)(now_ms - single_phase_tick) >= SUCTION_SINGLE_WAIT_MS) { Single_Transition(1u, now_ms); }
        return;
    }
    if (suction_single_phase == 1u && Pair_Enable(feedback, now_ms) != 0u) { Single_Transition(2u, now_ms); }
    if (suction_single_phase >= 2u && suction_single_phase <= 5u)
    {
        for (uint8_t i = 0u; i < 2u; i++)
        {
            if (suction_online[i] == 0u || feedback[i].status != 1u) { Single_Transition(6u, now_ms); }
        }
        if (suction_single_phase != 6u) { Pair_Move(feedback, now_ms); }
    }
    if (suction_single_phase == 6u) { Pair_Disable(); }
}












/** @brief 启动使能等待计时，并以首次有效反馈位置建立保持目标。
 * @param index 电机下标，0～2。@param feedback 非空反馈快照。
 * @param now_ms 当前时间，ms。@return 无。
 * @note 目标只采集一次，不随重力下落反复更新；使能前先下发该目标。 */
static void Manual_CapturePosition(uint8_t index, const DM4310_Feedback_t *feedback, uint32_t now_ms)
{
    if (index >= DM_MOTOR_NUM || feedback == NULL) { return; }
    if (manual_started[index] == 0u)
    {
        manual_started[index] = 1u;
        (void)now_ms;
    }
    if (manual_captured[index] == 0u && suction_online[index] != 0u &&
        feedback->status <= 1u && isfinite(feedback->pos_rad))
    {
        target_rad[index] = feedback->pos_rad;
        manual_captured[index] = 1u;
    }
}

/** @brief 上电捕获当前位置并使能保持，完成后处理单轴遥控目标。
 * @param index 电机下标，0～2。@param now_ms 当前时间，ms。
 * @return 无。@note 无限等待首次反馈及使能确认；已使能后反馈失联立即锁定故障。 */
static void Manual_AxisUpdate(uint8_t index, uint32_t now_ms)
{
    DM4310_Feedback_t feedback;
    DM4310_HandleTypeDef *motor;
    uint8_t request;
    int16_t steps = 0;
    uint32_t stamp;
    uint32_t irq_state;
    if (index >= DM_MOTOR_NUM) { return; }
    motor = &dm4310_motor[index];
    irq_state = __get_PRIMASK();
    __disable_irq();
    request = remote_action[index];
    stamp = remote_action_tick[index];
    remote_action[index] = 0u;
    if (index == 2u) { steps = motor3_pending_steps; motor3_pending_steps = 0; }
    __set_PRIMASK(irq_state);
    DM4310_Get_Feedback(motor, &feedback);
    suction_online[index] = Feedback_Online(&feedback, now_ms);
    Manual_CapturePosition(index, &feedback, now_ms);
    if (request != 0u && (uint32_t)(now_ms - stamp) <= CHASSIS_REMOTE_TIMEOUT_MS && suction_fault[index] == 0u)
    {
        float goal = (request == 1u) ? SUCTION_SINGLE_HOME_RAD :
                     ((index == 0u) ? SUCTION_PICK_MOTOR1_RAD : SUCTION_PICK_MOTOR2_RAD);

        if (manual_started[index] == 0u || goal != target_rad[index])
        {
            remote_moving[index] = 1u;
            remote_move_tick[index] = now_ms;
        }
        manual_started[index] = 1u;
        target_rad[index] = goal;
    }
    if (index == 2u && steps != 0 && suction_fault[index] == 0u &&
        (uint32_t)(now_ms - stamp) <= CHASSIS_REMOTE_TIMEOUT_MS)
    {
        float goal = target_rad[index] + (float)steps * SUCTION_MOTOR3_STEP_RAD;
        /* 超出协议位置量程时拒绝本次增量，避免驱动静默限幅。 */
        if (isfinite(goal) && fabsf(goal) <= motor->angle_max_rad)
        {
            target_rad[index] = goal;
            remote_moving[index] = 1u;
            remote_move_tick[index] = now_ms;
        }
    }
    if (manual_started[index] == 0u || suction_fault[index] != 0u)
    {
        (void)DM4310_Disable(motor);
        return;
    }
    if ((suction_online[index] != 0u && (feedback.status > 1u || !isfinite(feedback.pos_rad))) ||
        (manual_enabled[index] != 0u && (suction_online[index] == 0u || feedback.status != 1u)))
    {
        suction_fault[index] = 1u;
    }
    else if (suction_online[index] != 0u && feedback.status == 1u)
    {
        if (manual_enabled[index] == 0u) { remote_move_tick[index] = now_ms; }
        manual_enabled[index] = 1u;
        if (fabsf(feedback.pos_rad - target_rad[index]) <= SUCTION_SINGLE_TOL_RAD) { remote_moving[index] = 0u; }
        if ((remote_moving[index] != 0u && (uint32_t)(now_ms - remote_move_tick[index]) > SUCTION_SINGLE_TIMEOUT_MS) ||
            DM4310_AngleOmegaMode(motor, target_rad[index], SUCTION_SINGLE_SPEED_RADPS) != HAL_OK)
        { suction_fault[index] = 1u; }
    }
    else if (suction_online[index] != 0u)
    {
        if (DM4310_AngleOmegaMode(motor, target_rad[index], SUCTION_SINGLE_SPEED_RADPS) != HAL_OK || DM4310_Enable(motor) != HAL_OK)
        { suction_fault[index] = 1u; }
    }
    if (suction_fault[index] != 0u) { (void)DM4310_Disable(motor); }
}

/** @brief 1、2 号归零后开放指令，3 号捕获当前位置使能保持，接收相对角度动作。
 * @param now_ms 当前 HAL 时间，ms。@return 无。 */
static void Manual_Update(uint32_t now_ms)
{
    if (manual_boot_started == 0u)
    {
        manual_boot_started = 1u;
        manual_boot_tick = now_ms;
    }
    if ((uint32_t)(now_ms - manual_boot_tick) < SUCTION_SINGLE_WAIT_MS)
    {
        (void)DM4310_Disable(&dm4310_motor[0]);
        (void)DM4310_Disable(&dm4310_motor[1]);
        (void)DM4310_Disable(&dm4310_motor[2]);
        return;
    }
    if (suction_boot_phase == SUCTION_BOOT_WAIT) { suction_boot_phase = SUCTION_BOOT_MOVING; }
    for (uint8_t i = 0u; i < 2u; i++)
    {
        if (i == 1u && (uint32_t)(now_ms - manual_boot_tick) < SUCTION_MOTOR2_BOOT_WAIT_MS)
        {
            (void)DM4310_Disable(&dm4310_motor[i]);
            continue;
        }
        Manual_AxisUpdate(i, now_ms);
        if (suction_fault[i] == 0u && manual_enabled[i] != 0u && manual_home_done[i] == 0u)
        {
            DM4310_Feedback_t feedback;
            DM4310_Get_Feedback(&dm4310_motor[i], &feedback);
            if (manual_home_started[i] == 0u)
            {
                manual_home_started[i] = 1u;
                manual_home_tick[i] = now_ms;
                target_rad[i] = SUCTION_SINGLE_HOME_RAD;
                remote_moving[i] = 1u;
                remote_move_tick[i] = now_ms;
            }
            if (fabsf(feedback.pos_rad - SUCTION_SINGLE_HOME_RAD) <= SUCTION_SINGLE_TOL_RAD)
            {
                if (manual_home_settling[i] == 0u)
                {
                    manual_home_settling[i] = 1u;
                    manual_home_settle_tick[i] = now_ms;
                }
                if ((uint32_t)(now_ms - manual_home_settle_tick[i]) >= SUCTION_SINGLE_SETTLE_MS)
                {
                    manual_home_done[i] = 1u;
                    remote_moving[i] = 0u;
                }
            }
            else { manual_home_settling[i] = 0u; }
            if (manual_home_done[i] == 0u &&
                (uint32_t)(now_ms - manual_home_tick[i]) > SUCTION_SINGLE_TIMEOUT_MS)
            { suction_fault[i] = 1u; }
        }
        if (suction_fault[i] != 0u) { (void)DM4310_Disable(&dm4310_motor[i]); }
    }
    if (suction_fault[0] != 0u || suction_fault[1] != 0u)
    {
        suction_armed = 0u;
        suction_boot_phase = SUCTION_BOOT_FAULT;
    }
    else if (manual_home_done[0] != 0u && manual_home_done[1] != 0u)
    {
        suction_armed = 1u;
        suction_boot_phase = SUCTION_BOOT_DONE;
    }
    if (suction_armed != 0u || manual_started[2] != 0u)
    { Manual_AxisUpdate(2u, now_ms); }
    else { (void)DM4310_Disable(&dm4310_motor[2]); }
}
/** @brief 角度观察模式：三轴只发送失能帧并刷新反馈在线状态。
 * @param now_ms 当前时间，ms。@return 无。
 * @note 不存零、不清错、不发送使能或位置目标；角度由 CAN 接收回调更新。 */
static void Observe_Update(uint32_t now_ms)
{
    suction_armed = 0u;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    {
        DM4310_Feedback_t feedback;
        DM4310_Set_Mode(&dm4310_motor[i], eDM4310_ANGLE_OMEGA);
        (void)DM4310_Disable(&dm4310_motor[i]);
        DM4310_Get_Feedback(&dm4310_motor[i], &feedback);
        suction_online[i] = Feedback_Online(&feedback, now_ms);
    }
}
/** @brief 吸盘任务，每 10 ms 执行自举、保持或配置选中的调试流程。
 * @param argument 未使用。
 * @note 1 号等待 3 秒、2 号等待 6 秒后归零；两轴到位后 3 号使能保持，不自动归零。 */
void Suction_Task(void *argument)
{
    uint32_t tick = osKernelGetTickCount();
    uint32_t period = osKernelGetTickFreq() * SUCTION_PERIOD_MS / 1000u;
    DM4310_Mode_e stop_mode = eDM4310_ANGLE_OMEGA;
    (void)argument;
    if (period == 0u) { Error_Handler(); return; }
    for (;;)
    {
        uint32_t now_ms = HAL_GetTick();
        if (Remote_IsEmergencyStopped() != 0u)
        {
            suction_armed = 0u;
            /* Alternate the two used modes; each pass fits all motors in the TX FIFO. */
            for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
            {
                DM4310_Set_Mode(&dm4310_motor[i], stop_mode);
                (void)DM4310_Disable(&dm4310_motor[i]);
            }
            stop_mode = (stop_mode == eDM4310_ANGLE_OMEGA) ? eDM4310_MIT : eDM4310_ANGLE_OMEGA;
        }
        else if (SUCTION_ANGLE_OBSERVE_MODE != 0u)
        {
            Observe_Update(now_ms);
        }
        else if (SUCTION_PAIR_AUTO_MODE != 0u)
        {
            Pair_Update(now_ms);
        }
        else if (SUCTION_SINGLE_AUTO_MODE != 0u)
        {
            Single_Update(now_ms);
        }
        else if (SUCTION_CALIBRATION_MODE != 0u)
        {
            Calibration_Update(now_ms);
        }
        else
        {
            Manual_Update(now_ms);
        }
        tick += period;
        if ((int32_t)(tick - osKernelGetTickCount()) <= 0)
        {
            tick = osKernelGetTickCount() + period;
        }
        (void)osDelayUntil(tick);
    }
}
