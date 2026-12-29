#include "remote_store.h"
#include "remote_crc.h"
#include <stddef.h>
#include <string.h>

/* Verify fixed 40-byte (20 halfwords) layout with no unexpected padding */
typedef char remote_store_size_check_t[(sizeof(remote_store_record_t) == 40U) ? 1 : -1];

void remote_store_set_defaults(remote_store_data_t *data)
{
    uint8_t i;

    if (data == NULL)
    {
        return;
    }

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        joy_cal_set_default(&data->cal[i]);
    }
    data->habits = REMOTE_DEFAULT_HABITS;
    data->id = REMOTE_DEFAULT_ID;
}

bool remote_store_pack(const remote_store_data_t *data, remote_store_record_t *rec)
{
    uint8_t i;

    if (data == NULL || rec == NULL)
    {
        return false;
    }

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        if (!joy_cal_is_valid(&data->cal[i]))
        {
            return false;
        }
    }

    memset(rec, 0, sizeof(*rec));
    rec->magic = REMOTE_FLASH_MAGIC;
    rec->version = REMOTE_FLASH_VERSION;
    rec->reserved = 0U;
    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        rec->cal[i] = data->cal[i];
    }
    rec->habits = data->habits;
    rec->id = data->id;
    rec->pad = 0U;
    rec->crc32 = Remote_CRC32((const uint8_t *)rec, (uint16_t)offsetof(remote_store_record_t, crc32));
    return true;
}

bool remote_store_unpack(const remote_store_record_t *rec, remote_store_data_t *out)
{
    uint32_t expected_crc;
    uint8_t i;

    if (rec == NULL || out == NULL)
    {
        return false;
    }

    if (rec->magic != REMOTE_FLASH_MAGIC || rec->version != REMOTE_FLASH_VERSION)
    {
        return false;
    }

    expected_crc = Remote_CRC32((const uint8_t *)rec, (uint16_t)offsetof(remote_store_record_t, crc32));
    if (rec->crc32 != expected_crc)
    {
        return false;
    }

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        if (!joy_cal_is_valid(&rec->cal[i]))
        {
            return false;
        }
    }

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        out->cal[i] = rec->cal[i];
    }
    out->habits = rec->habits;
    out->id = rec->id;
    return true;
}
