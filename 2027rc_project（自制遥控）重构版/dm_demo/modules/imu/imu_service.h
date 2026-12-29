#ifndef MODULES_IMU_SERVICE_H
#define MODULES_IMU_SERVICE_H

#include <stdint.h>
#include "bsp_can.h"
#include "daemon.h"
#include "gyro_MINS500.h"

extern Gyro MINS500_data;

void imu_service_init(daemon_t *daemon);
void imu_service_hw_init_rs485(void);
void imu_service_poll_rs485(uint32_t now_ms);
void imu_service_on_can3_rx(const bsp_can_rx_frame_t *frame, void *ctx);

#endif /* MODULES_IMU_SERVICE_H */
