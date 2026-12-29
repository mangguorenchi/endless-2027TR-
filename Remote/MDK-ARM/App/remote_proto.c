#include "remote_proto.h"
#include "remote_crc.h"
#include <stddef.h>
#include <string.h>

void remote_eq_init(remote_event_queue_t *q)
{
    if (q == NULL)
    {
        return;
    }
    memset(q, 0, sizeof(*q));
}

bool remote_eq_push(remote_event_queue_t *q, const remote_event_t *ev)
{
    if (q == NULL || ev == NULL)
    {
        return false;
    }
    if (q->count >= REMOTE_EVENT_QUEUE_CAP)
    {
        q->overflow_cnt++;
        return false;
    }
    q->items[q->tail] = *ev;
    q->tail = (uint8_t)((q->tail + 1U) % REMOTE_EVENT_QUEUE_CAP);
    q->count++;
    return true;
}

bool remote_eq_pop(remote_event_queue_t *q, remote_event_t *ev)
{
    if (q == NULL || ev == NULL || q->count == 0U)
    {
        return false;
    }
    *ev = q->items[q->head];
    q->head = (uint8_t)((q->head + 1U) % REMOTE_EVENT_QUEUE_CAP);
    q->count--;
    return true;
}

void remote_eq_clear(remote_event_queue_t *q)
{
    if (q == NULL)
    {
        return;
    }
    q->head = 0U;
    q->tail = 0U;
    q->count = 0U;
}

void remote_frame_build(const remote_frame_input_t *in, uint8_t out[REMOTE_WIRELESS_FRAME_LEN])
{
    uint8_t i;
    uint8_t no_res_mask = 0U;
    uint8_t speed_pct;
    uint8_t lift_pct;

    if (in == NULL || out == NULL)
    {
        return;
    }

    out[0] = 0xAEU;

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        uint16_t val = in->joy_x100[i];
        if (val > REMOTE_JOY_MAX_X100)
        {
            val = REMOTE_JOY_MAX_X100;
        }
        out[1U + i * 2U] = (uint8_t)(val >> 8);
        out[2U + i * 2U] = (uint8_t)(val & 0xFFU);
    }

    speed_pct = (in->chassis_speed_pct <= 100U) ? in->chassis_speed_pct : REMOTE_DEFAULT_SPEED_PCT;
    lift_pct  = (in->lift_jog_pct <= 100U) ? in->lift_jog_pct : REMOTE_DEFAULT_LIFT_PCT;

    for (i = 0U; i < 4U; i++)
    {
        if (in->no_res_btn[i] != 0U)
        {
            no_res_mask |= (uint8_t)(1U << i);
        }
    }

    out[9]  = (uint8_t)(0x80U | speed_pct);
    out[10] = (uint8_t)((no_res_mask << 4) | (in->res_btn & 0x0FU));
    out[11] = in->other_data[0];
    out[12] = in->other_data[1];
    out[13] = in->other_data[2];
    out[14] = (uint8_t)(0x80U | lift_pct);
    out[15] = Remote_CRC8(out, 15U);
    out[16] = 0xFFU;
    out[17] = 0xFEU;
}
