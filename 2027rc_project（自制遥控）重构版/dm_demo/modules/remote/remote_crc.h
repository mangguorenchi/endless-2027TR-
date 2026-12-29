#ifndef MODULES_REMOTE_CRC_H
#define MODULES_REMOTE_CRC_H

#include <stddef.h>
#include <stdint.h>

/* CRC-8（多项式 0x07，初值 0x00），与发射端 Remote 100% 一致 */
static inline uint8_t Remote_CRC8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00u;
    size_t i;
    uint8_t bit;
    for (i = 0u; i < len; i++)
    {
        crc ^= data[i];
        for (bit = 0u; bit < 8u; bit++)
        {
            crc = (uint8_t)(((crc & 0x80u) != 0u) ? ((((uint32_t)crc) << 1) ^ 0x07u) : (((uint32_t)crc) << 1));
        }
    }
    return crc;
}

#endif /* MODULES_REMOTE_CRC_H */
