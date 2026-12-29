/**
 * @file    imu_modbus.c
 * @brief   HIPNUC HI14R2-485-000  Modbus RTU 主机
 *
 * 默认参数：从机地址 0x50，115200 8N1
 * 读取寄存器 0x34~0x42（15 个）：
 *   0x34-0x36  ACC X/Y/Z  i16  ×0.00048828 G
 *   0x37-0x39  GYR X/Y/Z  i16  ×0.061035   deg/s
 *   0x3A-0x3C  MAG X/Y/Z  i16  ×0.030517   uT
 *   0x3D-0x3E  ROLL       i32  ×0.001      deg
 *   0x3F-0x40  PITCH      i32  ×0.001      deg
 *   0x41-0x42  YAW        i32  ×0.001      deg
 */

#include "imu_modbus.h"
#include "hipnuc.h"
#include "gyro_HI14.h"       /* hi14 诊断结构 + HI14_ApplySensorYaw() */
#include "imu_service.h"     /* MINS500_data（底盘实际用的 Gyro 结构） */
#include "usart.h"
#include "main.h"
#include "iwdg.h"
#include <string.h>

/* Modbus 寄存器里的航向符号：厂商约定"顺时针为正"，本地"逆时针为正" → 取负。
 * 如果实测锁头方向相反（车越转越偏），把这里改成 (+1.0f) */
#define IMU_MB_YAW_SIGN (-1.0f)

#define IMU_MB_SLAVE 0x50u
#define IMU_MB_START 0x0034u
#define IMU_MB_COUNT 15u /* 0x34 ~ 0x42 */
#define IMU_MB_BYTES (IMU_MB_COUNT * 2u)

#define IMU_DE_ACTIVE_HIGH 1 /* 板载 485 收发芯片：DE 高 = 发送（与 Unitree_GO 驱动一致） */
#define IMU_DE_TX_LEVEL (IMU_DE_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define IMU_DE_RX_LEVEL (IMU_DE_ACTIVE_HIGH ? GPIO_PIN_RESET : GPIO_PIN_SET)

#define IMU_DE_PORT GPIOD
#define IMU_DE_PIN GPIO_PIN_4

volatile uint32_t g_imu_mb_ok = 0;
volatile uint32_t g_imu_mb_scan_done = 0; /* 扫描完成 */
volatile uint32_t g_imu_mb_found_id = 0;
volatile uint32_t g_imu_mb_found_inv = 0; /* 1 = 收发反相(A/B 对调) */
volatile uint32_t g_imu_mb_found_de = 0;
volatile uint32_t g_imu_mb_found_baud = 0;
volatile uint32_t g_imu_mb_found_port = 0; /* 0=A2B2/USART2 1=A1B1/USART3 */
volatile uint32_t g_imu_mb_scan_cnt = 0;   /* 尝试次数 */
static uint8_t s_imu_slave = IMU_MB_SLAVE;
static uint32_t s_imu_baud = 115200u;

/* 当前使用的 485 通道：0 = USART2/PD4(A2B2)，1 = USART3/PB14(A1B1) */
static uint8_t s_use_uart3 = 0;

static UART_HandleTypeDef *cur_u(void)
{
    return (s_use_uart3 != 0u) ? &huart3 : &huart2;
}

static void cur_de(uint8_t tx)
{
    GPIO_TypeDef *p = (s_use_uart3 != 0u) ? GPIOB : GPIOD;
    uint16_t n = (s_use_uart3 != 0u) ? GPIO_PIN_14 : GPIO_PIN_4;
    HAL_GPIO_WritePin(p, n, (tx != 0u) ? IMU_DE_TX_LEVEL : IMU_DE_RX_LEVEL);
}

volatile uint32_t g_imu_mb_err = 0;
/* 中断接收缓冲 */
volatile uint8_t g_imu_rx_done = 0;
uint8_t g_imu_rx_buf[3 + IMU_MB_BYTES + 2];

/* 由 HAL_UART_RxCpltCallback 调用 */
/* USART2 中断入口（工程里原来没有） */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

void imu_modbus_rx_done(void)
{
    g_imu_rx_done = 1u;
}

/* Modbus CRC16 (poly 0xA001, init 0xFFFF, 低字节在前) */
static uint16_t mb_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i, j;
    for (i = 0; i < len; i++)
    {
        crc ^= buf[i];
        for (j = 0; j < 8u; j++)
        {
            if (crc & 1u)
            {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            }
            else
            {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

static int16_t rd_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static int32_t rd_i32(const uint8_t *p)
{
    /* 高字在前：reg0 = high, reg1 = low */
    int32_t hi = (int32_t)(((uint16_t)p[0] << 8) | p[1]);
    int32_t lo = (int32_t)(((uint16_t)p[2] << 8) | p[3]);
    return (hi << 16) | (lo & 0xFFFF);
}

/* ===== 把 IMU 航向喂给底盘航向环（Modbus 和"主动输出"两条路共用） ===== */
static void imu_mb_apply_yaw(const volatile hipnuc_data_t *d)
{
    float yaw_raw = d->yaw * IMU_MB_YAW_SIGN;

    /* 归一到 ±180° */
    while (yaw_raw > 180.0f)
    {
        yaw_raw -= 360.0f;
    }
    while (yaw_raw < -180.0f)
    {
        yaw_raw += 360.0f;
    }

    hi14.yaw_pm180 = yaw_raw;
    hi14.yaw_360 = (yaw_raw < 0.0f) ? (yaw_raw + 360.0f) : yaw_raw;
    hi14.roll = d->roll;
    hi14.pitch = d->pitch;
    hi14.gyro[0] = d->gyr[0];
    hi14.gyro[1] = d->gyr[1];
    hi14.gyro[2] = d->gyr[2];
    hi14.acc[0] = d->acc[0];
    hi14.acc[1] = d->acc[1];
    hi14.acc[2] = d->acc[2];
    hi14.temp = (float)d->temperature;
    hi14.stamp_ms = d->tick;
    hi14.frame_count++;

    /* 与 CAN 那路共用"上电从 180° 起算"的累计逻辑 */
    HI14_ApplySensorYaw(&MINS500_data, hi14.yaw_pm180);
}

/* HIPNUC 5A A5 二进制帧回调（弱函数覆盖）：
 * 如果 HI14 配成"主动输出"而不是 Modbus 应答，就走这条路 */
void hipnuc_on_frame(const hipnuc_data_t *d)
{
    if (d == NULL)
    {
        return;
    }
    imu_mb_apply_yaw(d);
}

void imu_modbus_init(void)
{
    GPIO_InitTypeDef g = {0};

    /* DE 引脚：PD4 推挽输出，默认低（接收） */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    g.Pin = IMU_DE_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(IMU_DE_PORT, &g);
    HAL_GPIO_WritePin(IMU_DE_PORT, IMU_DE_PIN, IMU_DE_RX_LEVEL);

    /* USART2: 115200 8N1 */
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    (void)HAL_UART_Init(&huart2);

    /* ===== 自动扫描：波特率 × 节点 ID ===== */
    {
        static const uint32_t bauds[6] = {115200u, 400000u, 921600u, 230400u, 57600u, 460800u};
        static const uint8_t ids[3] = {0x50u, 0x01u, 0x08u};
        uint8_t bi, ii, k;
        for (bi = 0; bi < 6u && g_imu_mb_scan_done == 0u; bi++)
        {
            /* 设置波特率 */
            huart2.Init.BaudRate = bauds[bi];
            (void)HAL_UART_Init(&huart2);

            for (ii = 0; ii < 3u && g_imu_mb_scan_done == 0u; ii++)
            {
                uint8_t inv;
                for (inv = 0; inv < 2u && g_imu_mb_scan_done == 0u; inv++)
                {
                    huart2.AdvancedInit.AdvFeatureInit =
                        (inv != 0u) ? (UART_ADVFEATURE_TXINVERT_INIT | UART_ADVFEATURE_RXINVERT_INIT)
                                    : UART_ADVFEATURE_NO_INIT;
                    huart2.AdvancedInit.TxPinLevelInvert =
                        (inv != 0u) ? UART_ADVFEATURE_TXINV_ENABLE : UART_ADVFEATURE_TXINV_DISABLE;
                    huart2.AdvancedInit.RxPinLevelInvert =
                        (inv != 0u) ? UART_ADVFEATURE_RXINV_ENABLE : UART_ADVFEATURE_RXINV_DISABLE;
                    huart2.Init.BaudRate = bauds[bi];
                    (void)HAL_UART_Init(&huart2);
                    uint8_t q[8];
                    uint8_t r[8];
                    uint16_t crc;

                    HAL_IWDG_Refresh(&hiwdg1);
                    g_imu_mb_scan_cnt++;

                    q[0] = ids[ii];
                    q[1] = 0x03;
                    q[2] = 0x00;
                    q[3] = 0x34;
                    q[4] = 0x00;
                    q[5] = 0x01;
                    crc = mb_crc16(q, 6);
                    q[6] = (uint8_t)(crc & 0xFFu);
                    q[7] = (uint8_t)(crc >> 8);

                    HAL_GPIO_WritePin(IMU_DE_PORT, IMU_DE_PIN, IMU_DE_TX_LEVEL);
                    (void)HAL_UART_Transmit(&huart2, q, 8, 10);
                    HAL_GPIO_WritePin(IMU_DE_PORT, IMU_DE_PIN, IMU_DE_RX_LEVEL);

                    if (HAL_UART_Receive(&huart2, r, 7, 20) == HAL_OK)
                    {
                        if (r[0] == ids[ii] && r[1] == 0x03u && r[2] == 0x02u)
                        {
                            g_imu_mb_found_id = ids[ii];
                            g_imu_mb_found_baud = bauds[bi];
                            s_imu_slave = ids[ii];
                            s_imu_baud = bauds[bi];
                            g_imu_mb_found_inv = inv;
                            g_imu_mb_scan_done = 1u;
                        }
                    }
                    (void)k;
                }
            }
        }
        /* 扫完恢复到记录值（或默认值）。
         * 注意：HAL 只在 AdvFeatureInit 带 TXINVERT_INIT/RXINVERT_INIT 时才改 CR2 反相位，
         * NO_INIT 不会清除扫描最后一轮留下的反相。扫描失败时必须显式关掉，
         * 否则后面的 poll 会一直用反相收发，永远收不到应答。 */
        if (g_imu_mb_found_id == 0u)
        {
            huart2.AdvancedInit.AdvFeatureInit =
                UART_ADVFEATURE_TXINVERT_INIT | UART_ADVFEATURE_RXINVERT_INIT;
            huart2.AdvancedInit.TxPinLevelInvert = UART_ADVFEATURE_TXINV_DISABLE;
            huart2.AdvancedInit.RxPinLevelInvert = UART_ADVFEATURE_RXINV_DISABLE;
        }
        huart2.Init.BaudRate = s_imu_baud;
        (void)HAL_UART_Init(&huart2);
        g_imu_mb_scan_done = 1u;
    }
    /* ===== 额外探测 A1/B1（USART3，DE = PB14）===== */
    if (g_imu_mb_found_id == 0u)
    {
        static const uint32_t bauds2[4] = {115200u, 400000u, 921600u, 230400u};
        static const uint8_t ids2[2] = {0x50u, 0x01u};
        uint8_t bi2, ii2, inv2;

        __HAL_RCC_USART3_CLK_ENABLE();
        huart3.Init.BaudRate = 115200;
        huart3.Init.WordLength = UART_WORDLENGTH_8B;
        huart3.Init.StopBits = UART_STOPBITS_1;
        huart3.Init.Parity = UART_PARITY_NONE;
        huart3.Init.Mode = UART_MODE_TX_RX;
        huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
        huart3.Init.OverSampling = UART_OVERSAMPLING_16;
        huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
        (void)HAL_UART_Init(&huart3);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);

        for (bi2 = 0; bi2 < 4u && g_imu_mb_found_id == 0u; bi2++)
        {
            huart3.Init.BaudRate = bauds2[bi2];
            (void)HAL_UART_Init(&huart3);

            for (ii2 = 0; ii2 < 2u && g_imu_mb_found_id == 0u; ii2++)
            {
                for (inv2 = 0; inv2 < 2u && g_imu_mb_found_id == 0u; inv2++)
                {
                    uint8_t q[8], r[8];
                    uint16_t crc;

                    huart3.AdvancedInit.AdvFeatureInit =
                        (inv2 != 0u) ? (UART_ADVFEATURE_TXINVERT_INIT | UART_ADVFEATURE_RXINVERT_INIT)
                                     : UART_ADVFEATURE_NO_INIT;
                    huart3.AdvancedInit.TxPinLevelInvert =
                        (inv2 != 0u) ? UART_ADVFEATURE_TXINV_ENABLE : UART_ADVFEATURE_TXINV_DISABLE;
                    huart3.AdvancedInit.RxPinLevelInvert =
                        (inv2 != 0u) ? UART_ADVFEATURE_RXINV_ENABLE : UART_ADVFEATURE_RXINV_DISABLE;
                    huart3.Init.BaudRate = bauds2[bi2];
                    (void)HAL_UART_Init(&huart3);

                    q[0] = ids2[ii2];
                    q[1] = 0x03;
                    q[2] = 0x00;
                    q[3] = 0x34;
                    q[4] = 0x00;
                    q[5] = 0x01;
                    crc = mb_crc16(q, 6);
                    q[6] = (uint8_t)(crc & 0xFFu);
                    q[7] = (uint8_t)(crc >> 8);

                    HAL_IWDG_Refresh(&hiwdg1);
                    g_imu_mb_scan_cnt++;

                    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
                    (void)HAL_UART_Transmit(&huart3, q, 8, 10);
                    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);

                    if (HAL_UART_Receive(&huart3, r, 7, 20) == HAL_OK)
                    {
                        if (r[0] == ids2[ii2] && r[1] == 0x03u && r[2] == 0x02u)
                        {
                            s_use_uart3 = 1u;
                            s_imu_slave = ids2[ii2];
                            s_imu_baud = bauds2[bi2];
                            g_imu_mb_found_id = ids2[ii2];
                            g_imu_mb_found_baud = bauds2[bi2];
                            g_imu_mb_found_port = 1u;
                            g_imu_mb_found_inv = inv2;
                        }
                    }
                }
            }
        }
    }

    /* 按探测结果选择通道 */
    if (g_imu_mb_found_id != 0u && g_imu_mb_found_port == 1u)
    {
        s_use_uart3 = 1u;
    }
    else
    {
        s_use_uart3 = 0u;
    }
    g_imu_mb_scan_done = 1u;
}

/* ===== 非阻塞 Modbus 轮询 =====
 * 每 1ms 调一次：
 *   IDLE  -> 到 20ms 就发请求（8 字节，约 0.7ms）
 *   WAIT  -> 轮询 RXNE 收字节，收齐解析
 * 全程不阻塞电机控制环
 */
void imu_modbus_poll(void)
{
    uint8_t req[8];
    uint8_t rx[3 + IMU_MB_BYTES + 2];
    uint16_t crc;
    uint8_t need = (uint8_t)(3u + IMU_MB_BYTES + 2u);

    req[0] = s_imu_slave;
    req[1] = 0x03;
    req[2] = (uint8_t)(IMU_MB_START >> 8);
    req[3] = (uint8_t)(IMU_MB_START & 0xFFu);
    req[4] = 0x00;
    req[5] = (uint8_t)IMU_MB_COUNT;
    crc = mb_crc16(req, 6);
    req[6] = (uint8_t)(crc & 0xFFu);
    req[7] = (uint8_t)(crc >> 8);

    /* 发帧前清掉 485 切向或 EMI 残留的 UART 错误标志与脏字节，避免整帧偏移 1 字节导致 CRC 失败 */
    __HAL_UART_CLEAR_FLAG(cur_u(), UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    __HAL_UART_SEND_REQ(cur_u(), UART_RXDATA_FLUSH_REQUEST);

    cur_de(1);
    (void)HAL_UART_Transmit(cur_u(), req, 8, 3);
    cur_de(0);

    if (HAL_UART_Receive(cur_u(), rx, need, 8) != HAL_OK)
    {
        g_imu_mb_err++;
        return;
    }

    crc = mb_crc16(rx, (uint16_t)(need - 2u));
    if (rx[0] != s_imu_slave || rx[1] != 0x03u || rx[2] != IMU_MB_BYTES ||
        (uint8_t)(crc & 0xFFu) != rx[need - 2u] || (uint8_t)(crc >> 8) != rx[need - 1u])
    {
        g_imu_stats.crc_errors++;
        g_imu_mb_err++;
        return;
    }

    {
        const uint8_t *d = &rx[3];
        g_imu.acc[0] = (float)rd_i16(&d[0]) * 0.00048828f;
        g_imu.acc[1] = (float)rd_i16(&d[2]) * 0.00048828f;
        g_imu.acc[2] = (float)rd_i16(&d[4]) * 0.00048828f;
        g_imu.gyr[0] = (float)rd_i16(&d[6]) * 0.061035f;
        g_imu.gyr[1] = (float)rd_i16(&d[8]) * 0.061035f;
        g_imu.gyr[2] = (float)rd_i16(&d[10]) * 0.061035f;
        g_imu.mag[0] = (float)rd_i16(&d[12]) * 0.030517f;
        g_imu.mag[1] = (float)rd_i16(&d[14]) * 0.030517f;
        g_imu.mag[2] = (float)rd_i16(&d[16]) * 0.030517f;
        g_imu.roll = (float)rd_i32(&d[18]) * 0.001f;
        g_imu.pitch = (float)rd_i32(&d[22]) * 0.001f;
        g_imu.yaw = (float)rd_i32(&d[26]) * 0.001f;
        g_imu.tick = HAL_GetTick();
        g_imu.seq++;
    }

    g_imu_stats.bytes_in += need;
    g_imu_stats.frames_ok++;
    /* 把本次读到的航向喂给底盘航向环（与 CAN 路径共用 MINS500_data 累计逻辑） */
    imu_mb_apply_yaw(&g_imu);
    g_imu_mb_ok++;
}
