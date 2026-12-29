#include "robot_init.h"
#include "bsp_can.h"
#include "bsp_gpio.h"
#include "bsp_uart.h"
#include "bsp_wdt.h"
#include "cmsis_os2.h"
#include "daemon.h"
#include "FreeRTOS.h"
#include "imu_service.h"
#include "main.h"
#include "robot_bus.h"
#include "robot_config.h"
#include "task.h"
#include <stddef.h>

remote_proto_t g_remote_proto;
dji_motor_t g_wheel_motors[4];
dji_motor_t g_grip_motor;
dji_motor_t g_lift_motor;
odrive_motor_t g_odrive_motor;
odrive_single_ctrl_t g_odrive_ctrl;
robot_cmd_t g_robot_cmd;
chassis_app_t g_chassis_app;
gripper_lift_app_t g_gl_app;
suction_app_t g_suction_app;

volatile uint32_t g_robot_stack_free_words[5] = {0};

static uint8_t robot_dm_can_tx(bsp_can_bus_t bus,
                               uint16_t std_id,
                               const uint8_t *data,
                               uint8_t len,
                               void *tx_ctx)
{
    (void)tx_ctx;
    return bsp_can_send_std(bus, std_id, data, len);
}

static void robot_on_estop_isr(void *ctx)
{
    (void)ctx;
    bsp_gpio_pump_set(0u);
}

static void robot_on_remote_byte(uint8_t byte, uint32_t now_ms, void *ctx)
{
    (void)remote_proto_feed_byte((remote_proto_t *)ctx, byte, now_ms);
}

static void robot_on_remote_err(void *ctx)
{
    remote_proto_reset_parser((remote_proto_t *)ctx);
}

static void robot_on_remote_stall(void *ctx)
{
    remote_proto_mark_stalled((remote_proto_t *)ctx);
}

void Robot_Init(void)
{
    static const uint8_t k_wheel_ids[4] = {
        CHASSIS_MOTOR_ID_LF, CHASSIS_MOTOR_ID_RF, CHASSIS_MOTOR_ID_RB, CHASSIS_MOTOR_ID_LB
    };
    static const char *const k_wheel_names[4] = {
        "wheel_lf", "wheel_rf", "wheel_rb", "wheel_lb"
    };
    static const char *const k_dm_names[DM_MOTOR_NUM] = {
        "dm_1", "dm_2", "dm_3"
    };
    daemon_t *d_remote;
    daemon_t *d_grip;
    daemon_t *d_lift;
    daemon_t *d_imu;
    daemon_t *d_dm[DM_MOTOR_NUM];
    uint32_t now_ms = HAL_GetTick();
    uint8_t i;

    bsp_gpio_init();
    bsp_can_reset_registry();
    daemon_init_all();
    robot_bus_init();
    bsp_wdt_init(now_ms);

    /* 1. 注册遥控协议与离线守护 */
    d_remote = daemon_register("remote", CHASSIS_REMOTE_TIMEOUT_MS, NULL, NULL);
    remote_proto_init(&g_remote_proto, d_remote, robot_on_estop_isr, NULL);

    /* 2. 注册 FDCAN1 上的 6 台大疆 3508/C620 电机（ID1~4 底盘，ID5 夹爪，ID6 抬升） */
    for (i = 0u; i < 4u; i++)
    {
        daemon_t *dw = daemon_register(k_wheel_names[i], CHASSIS_FEEDBACK_TIMEOUT_MS, NULL, NULL);
        dji_motor_init(&g_wheel_motors[i], BSP_CAN_BUS_1, k_wheel_ids[i], dw);
        (void)bsp_can_register(BSP_CAN_BUS_1,
                               (uint32_t)(0x200u + k_wheel_ids[i]),
                               0x7FFu,
                               0u,
                               dji_motor_on_rx,
                               &g_wheel_motors[i]);
    }

    d_grip = daemon_register("grip_id5", GRIP_RX_TIMEOUT_MS, NULL, NULL);
    dji_motor_init(&g_grip_motor, BSP_CAN_BUS_1, GRIP_MOTOR_ID, d_grip);
    (void)bsp_can_register(BSP_CAN_BUS_1,
                           (uint32_t)(0x200u + GRIP_MOTOR_ID),
                           0x7FFu,
                           0u,
                           dji_motor_on_rx,
                           &g_grip_motor);

    d_lift = daemon_register("lift_id6", LIFT_RX_TIMEOUT_MS, NULL, NULL);
    dji_motor_init(&g_lift_motor, BSP_CAN_BUS_1, LIFT_MOTOR_ID, d_lift);
    (void)bsp_can_register(BSP_CAN_BUS_1,
                           (uint32_t)(0x200u + LIFT_MOTOR_ID),
                           0x7FFu,
                           0u,
                           dji_motor_on_rx,
                           &g_lift_motor);

    /* 3. 注册 FDCAN2 上的 3 台达妙 DM4310 电机（接收帧 ID 可为 0x000 或 can_id，由回调按 data[0] 精确分流） */
    for (i = 0u; i < DM_MOTOR_NUM; i++)
    {
        d_dm[i] = daemon_register(k_dm_names[i], DM_RX_TIMEOUT_MS, NULL, NULL);
    }
    suction_app_init(&g_suction_app, robot_dm_can_tx, NULL, d_dm);
    for (i = 0u; i < DM_MOTOR_NUM; i++)
    {
        (void)bsp_can_register(BSP_CAN_BUS_2,
                               0u,
                               0u,
                               0u,
                               dm_motor_on_rx,
                               &g_suction_app.motors[i]);
    }

    /* 4. 注册 IMU 服务（CAN3 保留热插拔监听，485 由独立低优 Imu_Task 轮询） */
    d_imu = daemon_register("imu", CHASSIS_YAW_TIMEOUT_MS, NULL, NULL);
    imu_service_init(d_imu);
    (void)bsp_can_register(BSP_CAN_BUS_3, 0u, 0u, 2u, imu_service_on_can3_rx, NULL);

#if (ODRIVE_TEST_ENABLE != 0u)
    /* 4b. 注册 ODrive 舵轮轮向电机（FDCAN1，精确掩码 0x7E0 只监听本节点 0x020~0x03F） */
    {
        daemon_t *d_odrv = daemon_register("odrive_1", ODRIVE_HB_TIMEOUT_MS, NULL, NULL);
        odrive_motor_init(&g_odrive_motor,
                          ODRIVE_CAN_BUS,
                          ODRIVE_NODE_ID,
                          ODRIVE_MAX_VEL_TURNS,
                          robot_dm_can_tx,
                          NULL,
                          d_odrv);
        (void)bsp_can_register(ODRIVE_CAN_BUS,
                               (uint32_t)((uint32_t)ODRIVE_NODE_ID << 5),
                               0x7E0u,
                               0u,
                               odrive_motor_on_rx,
                               &g_odrive_motor);
        odrive_single_ctrl_init(&g_odrive_ctrl,
                                ODRIVE_RUN_STATE,
                                ODRIVE_MIN_VEL_TURNS,
                                ODRIVE_MAX_VEL_TURNS,
                                ODRIVE_STICK_DEADBAND_PCT,
                                ODRIVE_HB_TIMEOUT_MS);
    }
#endif

    /* 5. 初始化业务状态机 */
    robot_cmd_init(&g_robot_cmd);
    chassis_app_init(&g_chassis_app);
    gripper_lift_app_init(&g_gl_app, now_ms);

    /* 6. 启动底层通信总线与遥控 Circular DMA 接收 */
    bsp_can_init_all();
    bsp_uart_remote_init(robot_on_remote_byte,
                         robot_on_remote_err,
                         robot_on_remote_stall,
                         &g_remote_proto);
}

/* ========================= FreeRTOS 5 任务入口 ========================= */

static void GripperLift_Task(void *argument)
{
    TickType_t wake_tick = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(GRIP_CONTROL_PERIOD_MS);
    uint32_t loop_cnt = 0u;
    (void)argument;

    for (;;)
    {
        uint32_t now_ms;
        gripper_lift_cmd_t cmd;
        dji_motor_fb_t grip_fb;
        dji_motor_fb_t lift_fb;
        int16_t grip_cur = 0;
        int16_t lift_cur = 0;
        int16_t group_1ff[4] = {0, 0, 0, 0};

        /* 先取反馈快照再读当前时钟，确保 now_ms >= last_rx_ms */
        robot_bus_sub_gl_cmd(&cmd);
        dji_motor_read_fb(&g_grip_motor, &grip_fb);
        dji_motor_read_fb(&g_lift_motor, &lift_fb);
        now_ms = HAL_GetTick();

        gripper_lift_app_step(&g_gl_app,
                              now_ms,
                              &cmd,
                              &grip_fb,
                              &lift_fb,
                              robot_estop_is_latched(),
                              &grip_cur,
                              &lift_cur);

        group_1ff[0] = grip_cur; /* ID5 */
        group_1ff[1] = lift_cur; /* ID6 */
        (void)dji_motor_send_group(BSP_CAN_BUS_1, 0x1FFu, group_1ff);

        robot_bus_pub_gl_fb(&g_gl_app.fb);
        bsp_wdt_checkin(BSP_WDT_TASK_GRIPPER_LIFT, now_ms);

        if ((++loop_cnt & 0xFFu) == 0u)
        {
            g_robot_stack_free_words[0] = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        }
        vTaskDelayUntil(&wake_tick, (period > 0u) ? period : 1u);
    }
}

static void Chassis_Task(void *argument)
{
    TickType_t wake_tick = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(CHASSIS_CONTROL_PERIOD_MS);
    uint32_t loop_cnt = 0u;
    (void)argument;

    for (;;)
    {
        uint32_t now_ms;
        chassis_cmd_t cmd;

#if (ODRIVE_TEST_ENABLE != 0u)
        /* 单轮左摇杆测试模式：接管 Chassis_Task，不发原四轮 3508 电流帧 0x200 */
        robot_bus_sub_chassis_cmd(&cmd);
        now_ms = HAL_GetTick();
        odrive_single_ctrl_step(&g_odrive_ctrl,
                                &g_odrive_motor,
                                &cmd,
                                robot_estop_is_latched(),
                                now_ms);
        bsp_wdt_checkin(BSP_WDT_TASK_CHASSIS, now_ms);
#else
        imu_data_t imu;
        dji_motor_fb_t wheel_fb[4];
        int16_t can_slots[4] = {0, 0, 0, 0};
        uint8_t i;

        robot_bus_sub_chassis_cmd(&cmd);
        robot_bus_sub_imu(&imu);
        for (i = 0u; i < 4u; i++)
        {
            dji_motor_read_fb(&g_wheel_motors[i], &wheel_fb[i]);
        }
        now_ms = HAL_GetTick();

        chassis_app_step(&g_chassis_app,
                         &cmd,
                         &imu,
                         wheel_fb,
                         robot_estop_is_latched(),
                         now_ms,
                         can_slots);

        (void)dji_motor_send_group(BSP_CAN_BUS_1, 0x200u, can_slots);
        robot_bus_pub_chassis_fb(&g_chassis_app.fb);
        bsp_wdt_checkin(BSP_WDT_TASK_CHASSIS, now_ms);
#endif

        if ((++loop_cnt & 0x7Fu) == 0u)
        {
            g_robot_stack_free_words[1] = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        }
        vTaskDelayUntil(&wake_tick, (period > 0u) ? period : 1u);
    }
}

static void RobotCmd_Task(void *argument)
{
    TickType_t wake_tick = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(ROBOT_CMD_PERIOD_MS);
    uint32_t loop_cnt = 0u;
    (void)argument;

    for (;;)
    {
        uint32_t now_ms;
        remote_data_t rsnap;
        uint8_t pump_on = 0u;

        remote_proto_get_data(&g_remote_proto, &rsnap);
        now_ms = HAL_GetTick();
        daemon_tick(now_ms);
        bsp_uart_remote_service(now_ms, rsnap.valid, rsnap.last_rx_ms, REMOTE_RX_RECOVER_MS);

        robot_cmd_step(&g_robot_cmd, &g_remote_proto, now_ms, &pump_on);
        bsp_gpio_pump_set(pump_on);

        now_ms = HAL_GetTick();
        bsp_wdt_checkin(BSP_WDT_TASK_ROBOT_CMD, now_ms);
        (void)bsp_wdt_service(now_ms);

        if ((++loop_cnt & 0x3Fu) == 0u)
        {
            g_robot_stack_free_words[2] = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        }
        vTaskDelayUntil(&wake_tick, (period > 0u) ? period : 1u);
    }
}

static void Suction_Task(void *argument)
{
    TickType_t wake_tick = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(SUCTION_PERIOD_MS);
    uint32_t loop_cnt = 0u;
    (void)argument;

    for (;;)
    {
        uint32_t now_ms = HAL_GetTick();
        suction_cmd_t cmd;

        robot_bus_sub_suction_cmd(&cmd);
        suction_app_step(&g_suction_app, now_ms, &cmd, robot_estop_is_latched());
        robot_bus_pub_suction_fb(&g_suction_app.fb);

        bsp_wdt_checkin(BSP_WDT_TASK_SUCTION, now_ms);

        if ((++loop_cnt & 0x1Fu) == 0u)
        {
            g_robot_stack_free_words[3] = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        }
        vTaskDelayUntil(&wake_tick, (period > 0u) ? period : 1u);
    }
}

static void Imu_Task(void *argument)
{
    uint32_t loop_cnt = 0u;
    (void)argument;

#if (CHASSIS_HEADING_ENABLE != 0u || CHASSIS_FIELD_ORIENTED_ENABLE != 0u)
    imu_service_hw_init_rs485();
    {
        TickType_t wake_tick = xTaskGetTickCount();
        const TickType_t period = pdMS_TO_TICKS(IMU_TASK_PERIOD_MS);
        for (;;)
        {
            imu_service_poll_rs485(HAL_GetTick());
            if ((++loop_cnt & 0x0Fu) == 0u)
            {
                g_robot_stack_free_words[4] = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
            }
            vTaskDelayUntil(&wake_tick, (period > 0u) ? period : 1u);
        }
    }
#else
    for (;;)
    {
        if ((loop_cnt++ & 0x03u) == 0u)
        {
            g_robot_stack_free_words[4] = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        }
        osDelay(500u);
    }
#endif
}

void Robot_CreateTasks(void)
{
    static const osThreadAttr_t k_gl_attr = {
        .name = "GripperLift",
        .stack_size = GRIP_TASK_STACK_BYTES,
        .priority = (osPriority_t)osPriorityAboveNormal1
    };
    static const osThreadAttr_t k_chassis_attr = {
        .name = "Chassis",
        .stack_size = CHASSIS_TASK_STACK_BYTES,
        .priority = (osPriority_t)osPriorityAboveNormal1
    };
    static const osThreadAttr_t k_cmd_attr = {
        .name = "RobotCmd",
        .stack_size = ROBOT_CMD_TASK_STACK_BYTES,
        .priority = (osPriority_t)osPriorityAboveNormal
    };
    static const osThreadAttr_t k_suction_attr = {
        .name = "Suction",
        .stack_size = SUCTION_TASK_STACK_BYTES,
        .priority = (osPriority_t)osPriorityNormal
    };
    static const osThreadAttr_t k_imu_attr = {
        .name = "Imu",
        .stack_size = IMU_TASK_STACK_BYTES,
        .priority = (osPriority_t)osPriorityBelowNormal
    };

    if (osThreadNew(GripperLift_Task, NULL, &k_gl_attr) == NULL ||
        osThreadNew(Chassis_Task, NULL, &k_chassis_attr) == NULL ||
        osThreadNew(RobotCmd_Task, NULL, &k_cmd_attr) == NULL ||
        osThreadNew(Suction_Task, NULL, &k_suction_attr) == NULL ||
        osThreadNew(Imu_Task, NULL, &k_imu_attr) == NULL)
    {
        Error_Handler();
    }
}
