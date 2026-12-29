#ifndef REMOTE_PROTO_H
#define REMOTE_PROTO_H

#include <stdbool.h>
#include <stdint.h>
#include "remote_config.h"

/* One-shot event sent in exactly one 20ms wireless frame */
typedef struct
{
    uint8_t res_button;     /* Low nibble 0..15 */
    uint8_t other_data[3];  /* Wireless frame bytes [11..13] */
} remote_event_t;

typedef struct
{
    remote_event_t items[REMOTE_EVENT_QUEUE_CAP];
    uint8_t head;
    uint8_t tail;
    uint8_t count;
    uint32_t overflow_cnt;
} remote_event_queue_t;

typedef struct
{
    uint16_t joy_x100[REMOTE_AXIS_COUNT]; /* 0..10000 for LX, LY, RX, RY */
    uint8_t chassis_speed_pct;            /* 0..100 */
    uint8_t lift_jog_pct;                 /* 0..100 */
    uint8_t no_res_btn[4];                /* 0 or 1 */
    uint8_t res_btn;                      /* 0..15 */
    uint8_t other_data[3];                /* bytes [11..13] */
} remote_frame_input_t;

void remote_eq_init(remote_event_queue_t *q);
bool remote_eq_push(remote_event_queue_t *q, const remote_event_t *ev);
bool remote_eq_pop(remote_event_queue_t *q, remote_event_t *ev);
void remote_eq_clear(remote_event_queue_t *q);

/**
 * @brief Encode 18-byte wireless control frame (100% compatible with dm_demo).
 */
void remote_frame_build(const remote_frame_input_t *in, uint8_t out[REMOTE_WIRELESS_FRAME_LEN]);

#endif /* REMOTE_PROTO_H */
