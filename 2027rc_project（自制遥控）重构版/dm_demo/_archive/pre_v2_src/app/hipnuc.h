/**
 * @file    hipnuc.h
 * @brief   HIPNUC HI14 / HI91 帧解析（RS-485 串口数据流）
 *
 * 协议要点：
 *   帧:  5A A5 | LEN(u16 小端) | CRC(u16 小端) | 数据域(LEN)
 *   CRC: CRC-16/XMODEM, poly 0x1021, init 0x0000, 无反射, 无最终异或
 *        校验范围 = 帧头(2)+LEN(2)+数据域，不含 CRC 本身
 *   tag: 0x91 = HI91（定长 82 字节帧），0x83 = HI83（变长）
 *
 * 用法：把串口收到的字节丢给 hipnuc_feed()，解析成功后回调 hipnuc_on_frame()
 */
#ifndef HIPNUC_H
#define HIPNUC_H

#include <stdint.h>

typedef struct {
    uint32_t seq;           /* 帧序号 */
    uint16_t main_status;
    int8_t   temperature;   /* °C */
    float    air_pressure;  /* Pa */
    uint32_t system_time;   /* ms */
    float    acc[3];        /* G */
    float    gyr[3];        /* deg/s */
    float    mag[3];        /* uT */
    float    roll, pitch, yaw;   /* deg */
    float    quat[4];       /* w,x,y,z */
    uint32_t tick;          /* HAL_GetTick() 收到时刻 */
} hipnuc_data_t;

typedef struct {
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t other_tags;
    uint32_t bytes_in;
    uint8_t  last_tag;
} hipnuc_stats_t;

extern volatile hipnuc_data_t  g_imu;
extern volatile hipnuc_stats_t g_imu_stats;

/** 喂入串口字节 */
void hipnuc_feed(const uint8_t *data, uint32_t len);

/** 解析器自检（用官方测试向量，不需要硬件）。返回 1 = 通过 */
int  hipnuc_selftest(void);

/** 弱函数：解析出一帧 HI91 时被调用，可在你的代码里覆盖 */
void hipnuc_on_frame(const hipnuc_data_t *d);

#endif /* HIPNUC_H */
