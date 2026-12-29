#include "imu_service.h"
#include "gyro_HI14.h"
#include "imu_modbus.h"
#include "main.h"
#include "robot_bus.h"
#include "robot_config.h"
#include "robot_crit.h"
#include <stddef.h>
#include <string.h>

Gyro MINS500_data = {0};

static daemon_t *s_imu_daemon = NULL;

static void imu_service_publish_snapshot(uint32_t now_ms)
{
    imu_data_t snap;
    uint32_t irq;

    memset(&snap, 0, sizeof(snap));
    irq = robot_irq_save();
    snap.yaw_deg = MINS500_data.real_yaw_1 * CHASSIS_YAW_SIGN;
    snap.gyro_z_dps = hi14.gyro[2] * CHASSIS_YAW_GYRO_SIGN;
    snap.roll_deg = hi14.roll;
    snap.pitch_deg = hi14.pitch;
    snap.last_tick_ms = hi14_yaw_tick_ms;
    snap.ok_cnt = g_imu_mb_ok + hi14.frame_count;
    snap.valid = (uint8_t)(MINS500_data.first_flag != 0u &&
                           robot_elapsed_ms(now_ms, hi14_yaw_tick_ms) < CHASSIS_YAW_TIMEOUT_MS);
    robot_irq_restore(irq);

    robot_bus_pub_imu(&snap);
    if (snap.valid != 0u && s_imu_daemon != NULL)
    {
        daemon_reload(s_imu_daemon, snap.last_tick_ms);
    }
}

void imu_service_init(daemon_t *daemon)
{
    s_imu_daemon = daemon;
    memset(&MINS500_data, 0, sizeof(MINS500_data));
    HI14_Init();
}

void imu_service_hw_init_rs485(void)
{
    imu_modbus_init();
}

void imu_service_poll_rs485(uint32_t now_ms)
{
    (void)now_ms;
    imu_modbus_poll();
    imu_service_publish_snapshot(HAL_GetTick());
}

void imu_service_on_can3_rx(const bsp_can_rx_frame_t *frame, void *ctx)
{
    FDCAN_RxHeaderTypeDef hdr;
    uint8_t data[8];
    (void)ctx;
    if (frame == NULL)
    {
        return;
    }
    memset(&hdr, 0, sizeof(hdr));
    hdr.Identifier = frame->id;
    hdr.IdType = (frame->is_ext != 0u) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    hdr.RxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = ((uint32_t)frame->dlc) << 16;
    memcpy(data, frame->data, 8u);

    HI14_CanRxProcess(&hdr, data, &MINS500_data);
    imu_service_publish_snapshot(frame->tick_ms);
}
