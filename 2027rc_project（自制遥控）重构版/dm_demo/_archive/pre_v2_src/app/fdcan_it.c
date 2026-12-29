#include "my_main.h"
#include "drv_can.h"
#include "chassis_control.h"
#include "chassis.h"
#include "fdcan_it.h"

#include "remote_Rx.h"
#include "usart_it.h"
#include "iwdg.h"
#include "gripper.h"
#include "config.h"
#include "suction.h"
#include "imu_modbus.h"
#include "hipnuc.h"
#include <math.h>

/* 夹爪正在使用的 C620 句柄，保留现有符号以兼容 gripper.c。 */
DJI_C620_HandleTypeDef test_3508;

/* HI14 IMU 的数据结构与解析已下沉到 bsp 驱动：bsp/chassis/gyro_HI14.c
 * 这里只保留"按 CAN ID 统计"这一项 app 层诊断用的表。 */

/* 收到的 CAN 帧按 ID 统计（诊断用） */
HI14_IdStat hi14_ids[HI14_ID_MAX] = {0};
uint8_t hi14_id_num = 0;

static void HI14_RecordId(FDCAN_RxHeaderTypeDef *hdr, const uint8_t *d)
{
    for (uint8_t i = 0; i < hi14_id_num; i++)
    {
        if (hi14_ids[i].id == hdr->Identifier && hi14_ids[i].idtype == (uint8_t)hdr->IdType)
        {
            hi14_ids[i].cnt++;
            return;
        }
    }
    if (hi14_id_num < HI14_ID_MAX)
    {
        hi14_ids[hi14_id_num].id = hdr->Identifier;
        hi14_ids[hi14_id_num].idtype = (uint8_t)hdr->IdType;
        hi14_ids[hi14_id_num].dlc = (uint8_t)hdr->DataLength;
        hi14_ids[hi14_id_num].cnt = 1u;
        for (uint8_t k = 0; k < 8u; k++)
        {
            hi14_ids[hi14_id_num].d[k] = d[k];
        }
        hi14_id_num++;
    }
}

/* ---------- HI14 波特率自动扫描 ----------
 * PSR 显示 Form Error、错误计数器打满 = 总线有活动但解不出帧，最常见原因就是波特率不匹配。
 * HI14 的 CAN 速率可配（1000/800/500/250/125 kbps，出厂默认 500k），这里每 2 秒收不到帧
 * 就切到下一档，一旦收到帧就自动锁定不再切换。FDCAN 内核时钟 = 120MHz。
 *   kbps = 120MHz / (Prescaler × (1 + TimeSeg1 + TimeSeg2))                        */
typedef struct
{
    uint16_t kbps;
    uint8_t psc;
    uint8_t seg1;
    uint8_t seg2;
} HI14_RateTypeDef;

static const HI14_RateTypeDef hi14_rates[] =
    {
        {1000, 3, 29, 10}, // 120M/(3×40)
        {800, 3, 39, 10},  // 120M/(3×50)
        {500, 3, 69, 10},  // 120M/(3×80)
        {250, 3, 139, 20}, // 120M/(3×160)
        {125, 6, 139, 20}, // 120M/(6×160)
};

#define HI14_RATE_SCAN 0 // 1=波特率自动扫描；0=固定用 MX_FDCAN3_Init 设的速率（500k）

#define HI14_RATE_NUM (sizeof(hi14_rates) / sizeof(hi14_rates[0]))

uint32_t hi14_bitrate_kbps = 500;  // 当前正在尝试/已锁定的速率（供 Vofa 观察）
static uint32_t hi14_rate_idx = 2; // 从 500k 开始（手册出厂默认）
static uint32_t hi14_scan_tick = 0;
static uint32_t hi14_scan_frames = 0;

static void HI14_ApplyRate(uint32_t idx)
{
    HAL_FDCAN_DeInit(&hfdcan3); // 回到 RESET，使下次 Init 重走 MspInit（时钟/引脚/中断）
    hfdcan3.Init.NominalPrescaler = hi14_rates[idx].psc;
    hfdcan3.Init.NominalSyncJumpWidth = hi14_rates[idx].seg2; // SJW ≤ TimeSeg2
    hfdcan3.Init.NominalTimeSeg1 = hi14_rates[idx].seg1;
    hfdcan3.Init.NominalTimeSeg2 = hi14_rates[idx].seg2;
    if (HAL_FDCAN_Init(&hfdcan3) == HAL_OK)
    {
        FDCAN_Init(&hfdcan3); // 全局滤波 + RX FIFO0 中断 + Start
    }
    hi14_bitrate_kbps = hi14_rates[idx].kbps;
}

/**
 * @brief 波特率自动扫描：2 秒内没有新帧就切下一档；收到帧后自动锁定
 */
void HI14_BitrateScan(void)
{
    if (hi14.frame_count != hi14_scan_frames) // 有新帧 → 当前速率正确，锁定
    {
        hi14_scan_frames = hi14.frame_count;
        hi14_scan_tick = HAL_GetTick();
        return;
    }

    if ((HAL_GetTick() - hi14_scan_tick) < 2000u)
        return;

    hi14_rate_idx = (hi14_rate_idx + 1u) % HI14_RATE_NUM;
    HI14_ApplyRate(hi14_rate_idx);
    hi14_scan_tick = HAL_GetTick();
}

/**
 * @brief:FDCAN中断回调函数
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
        return;

    if (hfdcan == &hfdcan1)
    {

        DJI_C620_GetFeedback(&wheelLF, &rx_header, rx_data);
        DJI_C620_GetFeedback(&wheelRF, &rx_header, rx_data);
        DJI_C620_GetFeedback(&wheelRB, &rx_header, rx_data);
        DJI_C620_GetFeedback(&wheelLB, &rx_header, rx_data);

        DJI_C620_GetFeedback(&test_3508, &rx_header, rx_data);
        if (rx_header.IdType == FDCAN_STANDARD_ID &&
            rx_header.RxFrameType == FDCAN_DATA_FRAME &&
            rx_header.DataLength == FDCAN_DLC_BYTES_8 &&
            rx_header.Identifier == (0x200u + GRIP_MOTOR_ID))
        {
            Gripper_OnFeedback(test_3508.angle, test_3508.speed,
                               test_3508.torque, HAL_GetTick());
        }
        if (rx_header.IdType == FDCAN_STANDARD_ID &&
            rx_header.RxFrameType == FDCAN_DATA_FRAME &&
            rx_header.DataLength == FDCAN_DLC_BYTES_8 &&
            rx_header.Identifier == (0x200u + LIFT_MOTOR_ID))
        {
            Lift_OnFeedback((uint16_t)(((uint16_t)rx_data[0] << 8) | rx_data[1]),
                            (int16_t)(((uint16_t)rx_data[2] << 8) | rx_data[3]),
                            (int16_t)(((uint16_t)rx_data[4] << 8) | rx_data[5]), HAL_GetTick());
        }
    }
    else if (hfdcan == &hfdcan2)
    {
        for (uint8_t i = 0; i < DM_MOTOR_NUM; i++)
        {
            DM4310_Get_MotorData(&dm4310_motor[i], &rx_header, rx_data, HAL_GetTick());
        }
    }
    else if (hfdcan == &hfdcan3)
    {
        HI14_RecordId(&rx_header, rx_data);                    // 诊断：按 CAN ID 统计
        HI14_CanRxProcess(&rx_header, rx_data, &MINS500_data); // bsp 驱动：解析 + 航向累计（原 MINS500 逻辑）
    }
}

/**
 * @brief FDCAN发送任务：底盘全向轮速度环控制（标准C620协议，直连电调）
 * @param argument RTOS 任务参数，未使用。
 * @return 无，常驻阻塞任务。
 * @note 四轮顺序 [LF, RF, RB, LB]；反馈保护由 CHASSIS_REQUIRE_ALL_FEEDBACK 选择逐轮或联动；指令过期全部归零。
 */
void App_FDCAN(void *argument)
{
    Chassis_Motor command = {0};
    const float directions[4] = {CHASSIS_DIR_LF, CHASSIS_DIR_RF, CHASSIS_DIR_RB, CHASSIS_DIR_LB};
    DJI_C620_HandleTypeDef *motors[4] = {&wheelLF, &wheelRF, &wheelRB, &wheelLB};
    uint32_t command_tick = 0u;
    uint32_t watchdog_tick = 0u;
    uint8_t received = 0u;
    TickType_t wake_tick = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(CHASSIS_CONTROL_PERIOD_MS);
#if (CHASSIS_HEADING_ENABLE != 0u)
    static uint8_t s_imu_inited = 0u;
    static uint32_t s_imu_poll_tick = 0u;
#else
    const uint8_t s_imu_inited = 1u;
#endif
    (void)argument;

    for (;;)
    {
        uint32_t now;
        uint8_t safe;
        /* 非阻塞取最新底盘目标，消除原 1ms 阻塞 + 1ms osDelay 导致的控制周期抖动。 */
        while (osMessageQueueGet(Chassis_To_CanHandle, &command, NULL, 0u) == osOK)
        {
            command_tick = HAL_GetTick();
            received = 1u;
        }
        now = HAL_GetTick();
        /* Send zero current before the potentially long first IMU scan. */
        safe = (s_imu_inited != 0u && received != 0u && (now - command_tick) <= CHASSIS_COMMAND_TIMEOUT_MS &&
                Remote_IsOnline() != 0u && Remote_IsEmergencyStopped() == 0u);
        for (uint8_t i = 0u; i < 4u; i++)
        {
            if (motors[i]->hcan == NULL || motors[i]->received_feedback == 0u ||
                (now - motors[i]->last_feedback_ms) > CHASSIS_FEEDBACK_TIMEOUT_MS)
            {
                if (CHASSIS_REQUIRE_ALL_FEEDBACK != 0u)
                {
                    safe = 0u;
                }
            }
        }
        for (uint8_t i = 0u; i < 4u; i++)
        {
            /* 单电机调试时，其他轮缺失不连带停车，本轮仍需新鲜反馈。 */
            if (safe != 0u && motors[i]->hcan != NULL &&
                motors[i]->received_feedback != 0u &&
                (now - motors[i]->last_feedback_ms) <= CHASSIS_FEEDBACK_TIMEOUT_MS)
            {
                motors[i]->target_speed = command.wheel_speed[i] * directions[i];
                DJI_C620_SpeedControl(motors[i]);
            }
            else
            {
                motors[i]->target_speed = 0.0f;
                motors[i]->target_current = 0;
                pid_reset(&motors[i]->speed_pid);
            }
        }
        /* Recheck at CAN submission so an interrupt during PID cannot send old current. */
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        if (Remote_IsEmergencyStopped() != 0u)
        {
            for (uint8_t i = 0u; i < 4u; i++) { motors[i]->target_current = 0; }
        }
        DJI_C620_SendCurrent(motors);
        __set_PRIMASK(irq);

#if (CHASSIS_HEADING_ENABLE != 0u)
        /* 仅在开启航向锁头时运行 485 IMU 轮询，关闭时避免每 200ms 阻塞电流环 6~9ms。 */
        if (s_imu_inited == 0u)
        {
            imu_modbus_init();
            s_imu_inited = 1u;
            wake_tick = xTaskGetTickCount();
        }
        if (s_imu_inited != 0u && (HAL_GetTick() - s_imu_poll_tick) >= 200u)
        {
            s_imu_poll_tick = HAL_GetTick();
            imu_modbus_poll();
        }
#endif

        /* 仅速度生产任务持续更新时喂狗；反馈失联仍持续发送零电流。 */
        if (received != 0u && (now - command_tick) <= CHASSIS_COMMAND_TIMEOUT_MS &&
            (now - watchdog_tick) >= 100u)
        {
            HAL_IWDG_Refresh(&hiwdg1);
            watchdog_tick = now;
        }
        vTaskDelayUntil(&wake_tick, (period_ticks > 0u) ? period_ticks : 1u);
    }
}

/* ================= 单 3508 测试（方案A：C620 直连） ================= */
/** @brief 发送单电机电流，未使用的三个槽位置零。
 * @param h 电机句柄，支持 ID 1～8；空指针或编号无效时不发送。
 * @note 同组其他槽位发送零；夹爪 ID5 使用 0x1FF，不覆盖底盘 0x200。 */
void C620_Single_Send(DJI_C620_HandleTypeDef *h)
{
    uint8_t data[8] = {0};
    uint8_t idx;
    if (h == NULL || h->hcan == NULL || h->id < 1u || h->id > 8u)
    {
        return;
    }
    idx = ((h->id - 1u) % 4u) * 2u; /* ID1 / ID5 均使用所在组的字节 0～1。 */
    data[idx] = (uint8_t)((h->target_current >> 8) & 0xFF);
    data[idx + 1] = (uint8_t)(h->target_current & 0xFF);

    FDCAN_TxHeaderTypeDef TxHeader = {0};
    TxHeader.Identifier = (h->id <= 4u) ? 0x200u : 0x1FFu;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = 8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;
    if (HAL_FDCAN_GetTxFifoFreeLevel(h->hcan) > 0)
    {
        HAL_FDCAN_AddMessageToTxFifoQ(h->hcan, &TxHeader, data);
    }
}

/** @brief ID5/6 共用一个电流帧，避免独立单电机帧将另一轴清零。 */
void C620_GripperLift_Send(int16_t gripper_current, int16_t lift_current)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    header.Identifier = 0x1ffu;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (Remote_IsEmergencyStopped() == 0u)
    {
        data[0] = (uint8_t)((uint16_t)gripper_current >> 8);
        data[1] = (uint8_t)gripper_current;
        data[2] = (uint8_t)((uint16_t)lift_current >> 8);
        data[3] = (uint8_t)lift_current;
    }
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0u)
    {
        (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
    }
    __set_PRIMASK(irq);
}

void Chassis_C620_Init(void)
{
    FDCAN_Init(&hfdcan1);
    DJI_C620_Init(&wheelLF, &hfdcan1, CHASSIS_MOTOR_ID_LF);
    DJI_C620_Init(&wheelRF, &hfdcan1, CHASSIS_MOTOR_ID_RF);
    DJI_C620_Init(&wheelRB, &hfdcan1, CHASSIS_MOTOR_ID_RB);
    DJI_C620_Init(&wheelLB, &hfdcan1, CHASSIS_MOTOR_ID_LB);

    DJI_C620_Init(&test_3508, &hfdcan1, GRIP_MOTOR_ID);
    Gripper_Init(HAL_GetTick());
    FDCAN_Init(&hfdcan2);

    FDCAN_Init(&hfdcan3); // 启动 HI14 IMU 所在总线（CANopen/J1939 接收；原来只在未调用的 Upper_Init 里启动）
    HI14_Init();          // bsp 驱动：清零 IMU 状态（解析在 bsp/chassis/gyro_HI14.c）

    /* 整定 v7：RB 轮摩擦特别低，闭环轻阻尼、超调 ~20%——单独降 Kp（不影响其他三轮） */
    wheelRB.speed_pid.kp = CHASSIS_RB_PID_KP;
}

/**
 * @brief 按五级优先顺序决定本回合是否启用航向锁头。
 * @param chassis 底盘状态
 * @param remote_online 1：遥控在线，0：失联。
 * @return 1：启用航向 PID 锁头；0：不锁头，转向交给手动输入。
 * @note 五级优先级从上到下排列，先命中先返回：
 *       1. 航向无效或遥控失联 → 不锁头；
 *       2. 左杆未推 → 不锁头；
 *       3. 右杆正在转 → 不锁头；
 *       4. 刚进入平移或刚转完 → 以当前朝向为新目标，本拍不锁头；
 *       5. 其余 → 锁定目标朝向。
 *       heading_ready 记录“是否已定过目标”：第 1～3 级都把它清 0，
 *       于是条件恢复时第 4 级必然命中，“刚进入平移”与“刚转完”两个边沿
 *       无需额外的上回合变量。
 */
#if (CHASSIS_HEADING_ENABLE != 0u)
static uint8_t Chassis_HeadingUpdate(Chassis_Data *chassis, uint8_t remote_online)
{
    static uint8_t heading_ready = 0u; /* 0：还没定过目标；1：target_yaw 已对齐当前朝向 */

    uint8_t moving;
    uint8_t turning;
    uint8_t yaw_valid;
    float yaw_deg;
    uint32_t yaw_tick_ms;
    if (chassis == NULL)
    {
        return 0u;
    }
    taskENTER_CRITICAL();
    yaw_valid = MINS500_data.first_flag;
    yaw_deg = MINS500_data.real_yaw_1 * CHASSIS_YAW_SIGN;
    yaw_tick_ms = hi14_yaw_tick_ms;
    taskEXIT_CRITICAL();
    chassis->current_yaw = yaw_deg;

    /* 航向有效 = 收到过 HI14 数据 且 未超时，两者必须同时成立，任一不满足即视为无效。 */
    yaw_valid = ((yaw_valid != 0) && ((HAL_GetTick() - yaw_tick_ms) < CHASSIS_YAW_TIMEOUT_MS)) ? 1u : 0u;
    /* 摇杆判零的依据：remote_Rx.c:128-136 已对四个轴做 10% 死区归零，松手时严格为 0。
     * 若该死区被改动或移除，判零会失效（中位漂移被当成操作），需改回显式门限比较。 */
    moving = ((chassis->input_world_velocity.Vx != 0) || (chassis->input_world_velocity.Vy != 0)) ? 1u : 0u;
    turning = (chassis->input_world_velocity.Vw != 0) ? 1u : 0u;

    /* 1 级：航向无效或遥控失联，不锁头；清 PID 防止恢复瞬间积分甩尾。 */
    if (yaw_valid == 0 || remote_online == 0)
    {
        heading_ready = 0u;
        pid_reset(&pid_w);
        return 0u;
    }

    /* 2 级：左杆未推，不锁头。此处清 heading_ready，等价于记录“平移结束”边沿，
     *      下次重新推杆时第 4 级会以新朝向重定目标。 */
    if (moving == 0u)
    {
        heading_ready = 0u;
        pid_reset(&pid_w);
        return 0u;
    }

    /* 3 级：右杆正在转，转向交给手动。清 heading_ready 等价于记录“转完要重定目标”。 */
    if (turning != 0u)
    {
        heading_ready = 0u;
        pid_reset(&pid_w);
        return 0u;
    }
    /* 4 级：刚进入平移或刚转完，以当前朝向为新目标，本拍先不锁。 */
    if (heading_ready == 0u)
    {
        chassis->target_yaw = yaw_deg;
        heading_ready = 1u;
        pid_reset(&pid_w);
        return 0u;
    }
    /* 5 级：锁定目标朝向，启用航向 PID。 */
    return 1u;
}
#endif /* CHASSIS_HEADING_ENABLE */

/**
 * @brief 直接读取自制遥控摇杆，更新底盘输入或执行失联清零。
 * @param chassis 底盘状态，输入为 -100～100 的归一化百分数；空指针返回离线。
 * @param speed_scale 输出车速比例，0～1；空指针返回离线。
 * @return 1：遥控在线，0：未收到有效帧或超时。
 * @note 左杆上下对应 x，左杆左右对应 y，右杆左右对应旋转。
 *       短临界区确保三个轴和车速比例属于同一帧。
 */
static uint8_t Chassis_RemoteUpdate(Chassis_Data *chassis, float *speed_scale)
{
    uint8_t online;
    if (chassis == NULL || speed_scale == NULL)
    {
        return 0u;
    }
    taskENTER_CRITICAL();
    online = Remote_IsOnline() != 0u && Remote_IsEmergencyStopped() == 0u;
    *speed_scale = (online != 0u) ? Remote_Rx.chassis_speed_percent * 0.01f : 0.0f;
    chassis->input_world_velocity.Vx = Remote_Rx.Left_Y * REMOTE_SIGN_FORWARD;
    chassis->input_world_velocity.Vy = Remote_Rx.Left_X * REMOTE_SIGN_LATERAL;
    chassis->input_world_velocity.Vw = Remote_Rx.Right_X * REMOTE_SIGN_ROTATION;
    taskEXIT_CRITICAL();
    chassis->stop_flag = (online == 0u) ? 1u : 0u;
    if (online == 0u)
    {
        chassis->input_world_velocity.Vx = 0.0f;
        chassis->input_world_velocity.Vy = 0.0f;
        chassis->input_world_velocity.Vw = 0.0f;
        chassis->planning_velocity.Vx = 0.0f;
        chassis->planning_velocity.Vy = 0.0f;
        chassis->planning_velocity.Vw = 0.0f;
        pid_reset(&pid_w);
    }
    return online;
}

/**
 * @brief 自制遥控直接驱动底盘，四轮目标通过长度 1 的队列交给电流任务。
 * @param argument RTOS 参数，未使用。
 * @return 无，按 CHASSIS_CONTROL_PERIOD_MS 阻塞运行。
 * @note 轮序 [LF, RF, RB, LB]；不绑定夹爪、吸盘或方向档位按键。
 */
void Chassis_Task(void *argument)
{
    Chassis_Data chassis = {stop};
    Chassis_Motor motor = {0};
    TickType_t wake_tick = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(CHASSIS_CONTROL_PERIOD_MS);
    (void)argument;
    Chassis_Init(&chassis, CHASSIS_WHEEL_RADIUS_M, CHASSIS_RADIUS_M);
    Chassis_Control(&chassis, mid_speed, 0u);
    for (;;)
    {
        Remote_RxService();
        float speed_scale;
        uint8_t online = Chassis_RemoteUpdate(&chassis, &speed_scale);
#if (CHASSIS_HEADING_ENABLE != 0u)
        uint8_t heading_hold = Chassis_HeadingUpdate(&chassis,
                                                     (uint8_t)(online != 0u && speed_scale > 0.0f));
#else
        /* 只读不用：不更新航向，current_yaw 保持 Chassis_Init 的 180°，映射与上电瞬间一致。 */
        uint8_t heading_hold = 0u;
        (void)online;
#endif
        Velocity_Planning(&chassis);
        Chassis_Control(&chassis, mid_speed, heading_hold);
        for (uint8_t i = 0u; i < 4u; i++)
        {
            /* 最终轮速同时缩放平移、旋转和锁头修正；0% 时四轮目标为零。 */
            motor.wheel_speed[i] = chassis.wheel_speed[i] * CHASSIS_WHEEL_SPEED_SCALE * speed_scale;
            motor.steer_angle[i] = chassis.steer_angle[i];
        }
        if (osMessageQueuePut(Chassis_To_CanHandle, &motor, 0u, 0u) != osOK)
        {
            /* 队列满时丢弃上一拍旧目标并覆盖写入最新目标，避免延迟叠加。 */
            Chassis_Motor stale;
            (void)osMessageQueueGet(Chassis_To_CanHandle, &stale, NULL, 0u);
            (void)osMessageQueuePut(Chassis_To_CanHandle, &motor, 0u, 0u);
        }
        vTaskDelayUntil(&wake_tick, (period_ticks > 0u) ? period_ticks : 1u);
    }
}
