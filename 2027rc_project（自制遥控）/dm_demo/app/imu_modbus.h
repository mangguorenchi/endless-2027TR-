/**
 * @file    imu_modbus.h
 * @brief   HI14 (RS-485) Modbus RTU 主机轮询
 *          从机地址 0x50，115200 8N1
 */
#ifndef IMU_MODBUS_H
#define IMU_MODBUS_H

#include <stdint.h>

/* 初始化（USART2 + RS485-2 A2/B2，DE = PD4） */
void imu_modbus_init(void);

/* 轮询一次（建议 10~20ms 调一次） */
void imu_modbus_poll(void);

/* 统计 */
extern volatile uint32_t g_imu_mb_ok;      /* 成功应答次数 */
extern volatile uint32_t g_imu_mb_err;     /* 失败次数 */
extern volatile uint32_t g_imu_mb_scan_done;
extern volatile uint32_t g_imu_mb_found_baud;
extern volatile uint32_t g_imu_mb_found_id;
extern volatile uint32_t g_imu_mb_found_inv;
extern volatile uint32_t g_imu_mb_scan_cnt;

#endif /* IMU_MODBUS_H */
