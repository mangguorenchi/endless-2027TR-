#ifndef __REMOTE_CRC_H
#define __REMOTE_CRC_H

#include <stdint.h>

/**
 * @brief 计算遥控协议 CRC-8 校验值
 * @param data 待校验数据指针
 * @param length 待校验数据长度
 * @retval CRC-8 校验结果
 * @note 多项式 0x07，初值 0，无输入输出反转，最终异或值为 0
 */
static inline uint8_t Remote_CRC8(const uint8_t *data, uint16_t length)
{
    uint8_t crc = 0;
    uint8_t bit;
    uint16_t i;

    for (i = 0; i < length; i++)
    {
        crc ^= data[i];

        for (bit = 0; bit < 8; bit++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }

    return crc;
}

#endif /* __REMOTE_CRC_H */
