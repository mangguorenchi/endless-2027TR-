#ifndef REMOTE_CRC_H
#define REMOTE_CRC_H

#include <stdint.h>

/**
 * @brief Compute wireless protocol CRC-8 (poly 0x07, init 0x00, no reflect, xorout 0x00).
 */
static inline uint8_t Remote_CRC8(const uint8_t *data, uint16_t length)
{
    uint8_t crc = 0U;
    uint16_t i;
    uint8_t bit;

    for (i = 0U; i < length; i++)
    {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++)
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

/**
 * @brief Compute IEEE 802.3 CRC-32 (poly 0xEDB88320) for Flash record integrity.
 */
static inline uint32_t Remote_CRC32(const uint8_t *data, uint16_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint16_t i;
    uint8_t bit;

    for (i = 0U; i < length; i++)
    {
        crc ^= (uint32_t)data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return ~crc;
}

#endif /* REMOTE_CRC_H */
