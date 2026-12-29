#ifndef REMOTE_STORE_H
#define REMOTE_STORE_H

#include <stdbool.h>
#include <stdint.h>
#include "joystick.h"
#include "remote_config.h"

typedef struct
{
    joy_axis_cal_t cal[REMOTE_AXIS_COUNT];
    uint8_t habits;
    uint8_t id;
} remote_store_data_t;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    joy_axis_cal_t cal[REMOTE_AXIS_COUNT];
    uint8_t habits;
    uint8_t id;
    uint16_t pad;
    uint32_t crc32;
} remote_store_record_t;

void remote_store_set_defaults(remote_store_data_t *data);
bool remote_store_pack(const remote_store_data_t *data, remote_store_record_t *rec);
bool remote_store_unpack(const remote_store_record_t *rec, remote_store_data_t *out);

#endif /* REMOTE_STORE_H */
