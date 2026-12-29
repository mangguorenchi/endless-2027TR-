#include "remote_proto.h"
#include "remote_crc.h"
#include "robot_bus.h"
#include "robot_crit.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define REMOTE_HEADER_BYTE  0xAEu
#define REMOTE_TRAILER_0    0xFFu
#define REMOTE_TRAILER_1    0xFEu

static float remote_apply_deadzone(float val, float deadzone)
{
    float abs_val = fabsf(val);
    float scaled;
    if (deadzone <= 0.0f || deadzone >= 100.0f)
    {
        return val;
    }
    if (abs_val <= deadzone)
    {
        return 0.0f;
    }
    scaled = (abs_val - deadzone) / (100.0f - deadzone) * 100.0f;
    if (scaled > 100.0f)
    {
        scaled = 100.0f;
    }
    return (val > 0.0f) ? scaled : -scaled;
}

static float remote_decode_axis(uint8_t hi, uint8_t lo, float deadzone)
{
    uint16_t raw = (uint16_t)(((uint16_t)hi << 8) | lo);
    float pct = ((0.01f * (float)raw) - 50.0f) / 50.0f * 100.0f;
    return remote_apply_deadzone(pct, deadzone);
}

static void remote_shift_to_next_header(remote_proto_t *p, uint8_t len)
{
    while (len > 1u)
    {
        uint8_t found = 0u;
        uint8_t i;
        for (i = 1u; i < len; i++)
        {
            if (p->rx_buf[i] == REMOTE_HEADER_BYTE)
            {
                uint8_t remain = (uint8_t)(len - i);
                uint8_t j;
                for (j = 0u; j < remain; j++)
                {
                    p->rx_buf[j] = p->rx_buf[i + j];
                }
                len = remain;
                found = 1u;
                break;
            }
        }
        if (found == 0u)
        {
            p->rx_pos = 0u;
            return;
        }
        if (len < 17u || p->rx_buf[16] == REMOTE_TRAILER_0)
        {
            p->rx_pos = len;
            return;
        }
    }
    p->rx_pos = 0u;
}

static void remote_push_action_isr(remote_proto_t *p, uint8_t btn, uint32_t now_ms)
{
    uint8_t next_head;
    if (btn == 0u)
    {
        return;
    }
    next_head = (uint8_t)((p->ev_head + 1u) % REMOTE_ACTION_QUEUE_CAP);
    if (next_head == p->ev_tail)
    {
        p->ev_drop_cnt++;
        return;
    }
    p->ev_btn[p->ev_head] = btn;
    p->ev_tick[p->ev_head] = now_ms;
    p->ev_head = next_head;
}

static void remote_decode_valid_frame(remote_proto_t *p, uint32_t now_ms)
{
    const uint8_t *f = p->rx_buf;
    uint8_t res_btn = (uint8_t)(f[10] & 0x0Fu);
    uint8_t estop_hit = 0u;
    uint32_t irq;
    uint8_t i;

    irq = robot_irq_save();
    p->data.last_rx_ms = now_ms;
    p->data.valid = 1u;
    p->data.rx_ok_cnt++;

    if (res_btn == REMOTE_ESTOP_BUTTON)
    {
        robot_estop_latch();
        estop_hit = 1u;
    }

    if (robot_estop_is_latched() != 0u)
    {
        /* 急停锁存后强制摇杆回中、保持位清零、拒绝一切非急停按键入队 */
        p->data.left_x = 0.0f;
        p->data.left_y = 0.0f;
        p->data.right_x = 0.0f;
        p->data.right_y = 0.0f;
        p->data.lift_jog_pct = REMOTE_LIFT_JOG_MID;
        for (i = 0u; i < 4u; i++)
        {
            p->data.no_res_btn[i] = 0u;
        }
        p->ev_head = p->ev_tail;
        robot_irq_restore(irq);

        if (p->daemon != NULL)
        {
            daemon_reload(p->daemon, now_ms);
        }
        if (estop_hit != 0u && p->on_estop_isr != NULL)
        {
            p->on_estop_isr(p->hook_ctx);
        }
        return;
    }

    p->data.left_x = remote_decode_axis(f[1], f[2], p->deadzone_pct);
    p->data.left_y = remote_decode_axis(f[3], f[4], p->deadzone_pct);
    p->data.right_x = remote_decode_axis(f[5], f[6], p->deadzone_pct);
    p->data.right_y = remote_decode_axis(f[7], f[8], p->deadzone_pct);

    if ((f[9] & 0x80u) != 0u && (f[9] & 0x7Fu) <= 100u)
    {
        p->data.chassis_speed_pct = (uint8_t)(f[9] & 0x7Fu);
    }
    else
    {
        p->data.chassis_speed_pct = REMOTE_CHASSIS_SPEED_DEFAULT;
    }

    for (i = 0u; i < 4u; i++)
    {
        p->data.no_res_btn[i] = (uint8_t)((f[10] >> (i + 4u)) & 0x01u);
    }

    p->data.other_data[0] = f[11];
    p->data.other_data[1] = f[12];
    p->data.other_data[2] = f[13];

    if ((f[14] & 0x80u) != 0u)
    {
        uint8_t jog = (uint8_t)(f[14] & 0x7Fu);
        p->data.lift_jog_pct = (jog <= 100u) ? jog : REMOTE_LIFT_JOG_MID;
    }
    else
    {
        p->data.lift_jog_pct = REMOTE_LIFT_JOG_MID;
    }

    if (res_btn != 0u)
    {
        remote_push_action_isr(p, res_btn, now_ms);
    }
    robot_irq_restore(irq);

    if (p->daemon != NULL)
    {
        daemon_reload(p->daemon, now_ms);
    }
}

void remote_proto_init(remote_proto_t *p,
                       daemon_t *daemon,
                       remote_estop_hook_t on_estop_isr,
                       void *hook_ctx)
{
    if (p == NULL)
    {
        return;
    }
    memset(p, 0, sizeof(*p));
    p->deadzone_pct = REMOTE_DEADZONE_PCT;
    p->data.chassis_speed_pct = REMOTE_CHASSIS_SPEED_DEFAULT;
    p->data.lift_jog_pct = REMOTE_LIFT_JOG_MID;
    p->daemon = daemon;
    p->on_estop_isr = on_estop_isr;
    p->hook_ctx = hook_ctx;
}

uint8_t remote_proto_feed_byte(remote_proto_t *p, uint8_t byte, uint32_t now_ms)
{
    if (p == NULL)
    {
        return 0u;
    }

    if (p->rx_pos == 0u)
    {
        if (byte != REMOTE_HEADER_BYTE)
        {
            return 0u;
        }
        p->rx_buf[0] = byte;
        p->rx_pos = 1u;
        return 0u;
    }

    if (p->rx_pos < REMOTE_WIRE_FRAME_LEN)
    {
        p->rx_buf[p->rx_pos] = byte;
        p->rx_pos++;
    }
    else
    {
        p->rx_pos = 0u;
        if (byte == REMOTE_HEADER_BYTE)
        {
            p->rx_buf[0] = byte;
            p->rx_pos = 1u;
        }
        return 0u;
    }

    if (p->rx_pos == 17u)
    {
        if (p->rx_buf[16] != REMOTE_TRAILER_0)
        {
            p->data.rx_err_cnt++;
            remote_shift_to_next_header(p, 17u);
        }
        return 0u;
    }

    if (p->rx_pos == REMOTE_WIRE_FRAME_LEN)
    {
        if (p->rx_buf[16] != REMOTE_TRAILER_0 ||
            p->rx_buf[17] != REMOTE_TRAILER_1 ||
            Remote_CRC8(p->rx_buf, 15u) != p->rx_buf[15])
        {
            p->data.rx_err_cnt++;
            remote_shift_to_next_header(p, REMOTE_WIRE_FRAME_LEN);
            return 0u;
        }
        p->rx_pos = 0u;
        remote_decode_valid_frame(p, now_ms);
        return 1u;
    }
    return 0u;
}

void remote_proto_reset_parser(remote_proto_t *p)
{
    uint32_t irq;
    if (p == NULL)
    {
        return;
    }
    irq = robot_irq_save();
    p->rx_pos = 0u;
    robot_irq_restore(irq);
}

void remote_proto_mark_stalled(remote_proto_t *p)
{
    uint32_t irq;
    if (p == NULL)
    {
        return;
    }
    irq = robot_irq_save();
    p->rx_pos = 0u;
    p->data.valid = 0u;
    robot_irq_restore(irq);
    if (p->daemon != NULL)
    {
        daemon_force_offline(p->daemon);
    }
}

void remote_proto_get_data(const remote_proto_t *p, remote_data_t *out)
{
    uint32_t irq;
    if (p == NULL || out == NULL)
    {
        return;
    }
    irq = robot_irq_save();
    *out = p->data;
    robot_irq_restore(irq);
}

uint8_t remote_proto_pop_action(remote_proto_t *p, uint8_t *out_btn, uint32_t *out_tick_ms)
{
    uint32_t irq;
    if (p == NULL || out_btn == NULL)
    {
        return 0u;
    }
    irq = robot_irq_save();
    if (p->ev_head == p->ev_tail)
    {
        robot_irq_restore(irq);
        return 0u;
    }
    *out_btn = p->ev_btn[p->ev_tail];
    if (out_tick_ms != NULL)
    {
        *out_tick_ms = p->ev_tick[p->ev_tail];
    }
    p->ev_tail = (uint8_t)((p->ev_tail + 1u) % REMOTE_ACTION_QUEUE_CAP);
    robot_irq_restore(irq);
    return 1u;
}

uint8_t remote_proto_is_online(const remote_proto_t *p, uint32_t now_ms, uint32_t timeout_ms)
{
    remote_data_t snap;
    if (p == NULL)
    {
        return 0u;
    }
    remote_proto_get_data(p, &snap);
    return (uint8_t)(snap.valid != 0u && robot_elapsed_ms(now_ms, snap.last_rx_ms) <= timeout_ms);
}
