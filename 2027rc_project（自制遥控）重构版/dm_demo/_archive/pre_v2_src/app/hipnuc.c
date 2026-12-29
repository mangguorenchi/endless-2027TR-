/**
 * @file    hipnuc.c
 * @brief   HIPNUC HI91 帧解析器实现
 */
#include "hipnuc.h"
#include <string.h>
#include "stm32h7xx_hal.h"

#define HIPNUC_BUF_SZ   640u
#define HI91_PAYLOAD    76u
#define TAG_HI91        0x91u
#define TAG_HI83        0x83u

volatile hipnuc_data_t  g_imu;
volatile hipnuc_stats_t g_imu_stats;

static uint8_t  s_buf[HIPNUC_BUF_SZ];
static uint32_t s_len;

__weak void hipnuc_on_frame(const hipnuc_data_t *d)
{
    (void)d;
}

/* ---------------- CRC-16/XMODEM ---------------- */
static uint16_t crc16_xmodem(const uint8_t *buf, uint32_t len, uint16_t crc)
{
    uint32_t i;
    for (i = 0; i < len; i++) {
        crc ^= (uint16_t)buf[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static float rd_f32(const uint8_t *p)
{
    float v;
    memcpy(&v, p, 4);
    return v;
}

static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* ---------------- HI91 解析 ---------------- */
static int parse_hi91(const uint8_t *p, hipnuc_data_t *out)
{
    uint16_t status;
    memcpy(&status, p + 1, 2);

    out->main_status  = status;
    out->temperature  = (int8_t)p[3];
    out->air_pressure = rd_f32(p + 4);
    out->system_time  = rd_u32(p + 8);
    for (int i = 0; i < 3; i++) {
        out->acc[i] = rd_f32(p + 12 + 4 * i);
        out->gyr[i] = rd_f32(p + 24 + 4 * i);
        out->mag[i] = rd_f32(p + 36 + 4 * i);
    }
    out->roll  = rd_f32(p + 48);
    out->pitch = rd_f32(p + 52);
    out->yaw   = rd_f32(p + 56);
    for (int i = 0; i < 4; i++) {
        out->quat[i] = rd_f32(p + 60 + 4 * i);
    }
    out->tick = HAL_GetTick();
    return 0;
}

/* ---------------- 主解析循环 ---------------- */
static void parse_buffer(void)
{
    while (s_len >= 6u) {
        /* 找帧头 */
        uint32_t idx = 0;
        while (idx + 1u < s_len &&
               !(s_buf[idx] == 0x5Au && s_buf[idx + 1u] == 0xA5u)) {
            idx++;
        }
        if (idx > 0u) {
            memmove(s_buf, s_buf + idx, s_len - idx);
            s_len -= idx;
            if (s_len < 6u) {
                return;
            }
        }
        if (!(s_buf[0] == 0x5Au && s_buf[1] == 0xA5u)) {
            return;
        }

        uint16_t plen = rd_u16(&s_buf[2]);
        if (plen < 1u || plen > 512u) {
            /* 假帧头：丢 1 字节重找 */
            memmove(s_buf, s_buf + 1, s_len - 1u);
            s_len -= 1u;
            continue;
        }
        if (s_len < 6u + plen) {
            return;                 /* 还没收满，等下次 */
        }

        uint16_t crc_rx   = rd_u16(&s_buf[4]);
        uint16_t crc_calc = crc16_xmodem(s_buf, 4u, 0x0000u);
        crc_calc = crc16_xmodem(s_buf + 6u, plen, crc_calc);

        if (crc_calc != crc_rx) {
            g_imu_stats.crc_errors++;
            memmove(s_buf, s_buf + 1, s_len - 1u);
            s_len -= 1u;
            continue;
        }

        const uint8_t *payload = &s_buf[6];
        uint8_t tag = payload[0];
        g_imu_stats.last_tag = tag;

        if (tag == TAG_HI91 && plen == HI91_PAYLOAD) {
            hipnuc_data_t d;
            memset(&d, 0, sizeof(d));
            parse_hi91(payload, &d);
            d.seq = g_imu_stats.frames_ok + 1u;
            memcpy((void *)&g_imu, &d, sizeof(d));
            g_imu_stats.frames_ok++;
            hipnuc_on_frame((const hipnuc_data_t *)&g_imu);
        } else {
            g_imu_stats.other_tags++;
        }

        memmove(s_buf, s_buf + 6u + plen, s_len - 6u - plen);
        s_len -= 6u + plen;
    }
}

void hipnuc_feed(const uint8_t *data, uint32_t len)
{
    g_imu_stats.bytes_in += len;

    while (len > 0u) {
        uint32_t space = HIPNUC_BUF_SZ - s_len;
        if (space == 0u) {
            /* 缓冲满，丢最老的 1/4 */
            uint32_t drop = HIPNUC_BUF_SZ / 4u;
            memmove(s_buf, s_buf + drop, s_len - drop);
            s_len -= drop;
            space = HIPNUC_BUF_SZ - s_len;
        }
        uint32_t n = (len < space) ? len : space;
        memcpy(s_buf + s_len, data, n);
        s_len += n;
        data += n;
        len  -= n;
        parse_buffer();
    }
}

/* ---------------- 自检：官方测试向量 ---------------- */
static const uint8_t k_test_frame[] = {
    0x5A, 0xA5, 0x4C, 0x00, 0x18, 0x4A,
    0x91, 0x08, 0x14, 0x23, 0x09, 0xA2, 0xC4, 0x47, 0x08, 0x15, 0x1C, 0x00,
    0xCC, 0xE8, 0x61, 0xBE, 0x9A, 0x35, 0x56, 0x3E, 0x65, 0xEA, 0x72, 0x3F,
    0x31, 0xD0, 0x7C, 0xBD, 0x75, 0xDD, 0xC5, 0xBB, 0x6B, 0xD7, 0x24, 0xBC,
    0x89, 0x88, 0xFC, 0x40, 0x01, 0x00, 0x6A, 0x41, 0xAB, 0x2A, 0x70, 0xC2,
    0x96, 0xD4, 0x50, 0x41, 0xED, 0x03, 0x43, 0x41, 0x41, 0xF4, 0xF4, 0xC2,
    0xCC, 0xCA, 0xF8, 0xBE, 0x73, 0x6A, 0x19, 0xBE, 0xF0, 0x00, 0x1C, 0x3D,
    0x8D, 0x37, 0x5C, 0x3F
};

int hipnuc_selftest(void)
{
    uint32_t crc = crc16_xmodem((const uint8_t *)"123456789", 9, 0x0000);
    if (crc != 0x31C3u) {
        return 0;
    }

    uint32_t before = g_imu_stats.frames_ok;
    s_len = 0;
    hipnuc_feed(k_test_frame, sizeof(k_test_frame));

    if (g_imu_stats.frames_ok != before + 1u) {
        return 0;
    }
    /* 官方示例值：温度 35°C，roll 13.052，pitch 12.188，yaw -122.477 */
    if (g_imu.temperature != 35) {
        return 0;
    }
    float dr = g_imu.roll - 13.052f;
    float dp = g_imu.pitch - 12.188f;
    float dy = g_imu.yaw - (-122.477f);
    if (dr < -0.01f || dr > 0.01f) return 0;
    if (dp < -0.01f || dp > 0.01f) return 0;
    if (dy < -0.01f || dy > 0.01f) return 0;
    return 1;
}
