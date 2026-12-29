#ifndef MODULES_MOTOR_DJI_MOTOR_H
#define MODULES_MOTOR_DJI_MOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "daemon.h"

typedef struct
{
    uint16_t raw_angle;     /* 单圈机械角 0..8191 */
    int16_t speed_rpm;      /* 转子转速 rpm */
    int16_t current_raw;    /* 实测转矩电流 C620 原始计数 */
    uint8_t temp_c;         /* 温度 °C */
    int32_t total_encoder;  /* 跨圈累计编码器计数 */
    uint32_t last_rx_ms;    /* 最近一次反馈时间戳 */
    uint32_t rx_frames;     /* 累计有效反馈帧数 */
} dji_motor_fb_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint8_t id;             /* 1..8（0x201..0x208） */
    uint16_t prev_angle;
    dji_motor_fb_t fb;
    daemon_t *daemon;
} dji_motor_t;

void dji_motor_init(dji_motor_t *m, bsp_can_bus_t bus, uint8_t id, daemon_t *daemon);

/* 注册到 bsp_can 的接收回调，也可直接由单元测试喂入模拟帧 */
void dji_motor_on_rx(const bsp_can_rx_frame_t *frame, void *ctx);

/* 临界区安全快照 */
void dji_motor_read_fb(const dji_motor_t *m, dji_motor_fb_t *out);

uint8_t dji_motor_is_online(const dji_motor_t *m, uint32_t now_ms, uint32_t timeout_ms);

/* 打包 4 槽位电流帧（含底层急停零电流硬闸）：estop!=0 时强制全 0 */
void dji_motor_pack_group(const int16_t slot_currents[4], uint8_t estop, uint8_t out_data[8]);

#if !defined(ROBOT_HOST_TEST)
/* 通过 bsp_can 线程安全发送 0x200 / 0x1FF 组帧（内置全局急停硬闸） */
uint8_t dji_motor_send_group(bsp_can_bus_t bus, uint16_t std_id, const int16_t slot_currents[4]);
#endif

#endif /* MODULES_MOTOR_DJI_MOTOR_H */
