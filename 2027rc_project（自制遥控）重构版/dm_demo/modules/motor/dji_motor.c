#include "dji_motor.h"
#include "robot_bus.h"
#include "robot_crit.h"
#include <stddef.h>
#include <string.h>

void dji_motor_init(dji_motor_t *m, bsp_can_bus_t bus, uint8_t id, daemon_t *daemon)
{
    if (m == NULL)
    {
        return;
    }
    memset(m, 0, sizeof(*m));
    m->bus = bus;
    m->id = id;
    m->daemon = daemon;
}

void dji_motor_on_rx(const bsp_can_rx_frame_t *frame, void *ctx)
{
    dji_motor_t *m = (dji_motor_t *)ctx;
    uint16_t angle;
    int16_t speed;
    int16_t current;
    uint8_t temp;
    int32_t delta;
    uint32_t irq;

    if (m == NULL || frame == NULL || m->id < 1u || m->id > 8u)
    {
        return;
    }
    if (frame->is_ext != 0u || frame->dlc != 8u || frame->id != (uint32_t)(0x200u + m->id))
    {
        return;
    }

    angle = (uint16_t)(((uint16_t)frame->data[0] << 8) | frame->data[1]);
    speed = (int16_t)(((uint16_t)frame->data[2] << 8) | frame->data[3]);
    current = (int16_t)(((uint16_t)frame->data[4] << 8) | frame->data[5]);
    temp = frame->data[6];

    irq = robot_irq_save();
    if (m->fb.rx_frames != 0u)
    {
        delta = (int32_t)angle - (int32_t)m->prev_angle;
        if (delta > 4096)
        {
            delta -= 8192;
        }
        else if (delta < -4096)
        {
            delta += 8192;
        }
        m->fb.total_encoder += delta;
    }
    m->prev_angle = angle;
    m->fb.raw_angle = angle;
    m->fb.speed_rpm = speed;
    m->fb.current_raw = current;
    m->fb.temp_c = temp;
    m->fb.last_rx_ms = frame->tick_ms;
    m->fb.rx_frames++;
    robot_irq_restore(irq);

    if (m->daemon != NULL)
    {
        daemon_reload(m->daemon, frame->tick_ms);
    }
}

void dji_motor_read_fb(const dji_motor_t *m, dji_motor_fb_t *out)
{
    uint32_t irq;
    if (m == NULL || out == NULL)
    {
        return;
    }
    irq = robot_irq_save();
    *out = m->fb;
    robot_irq_restore(irq);
}

uint8_t dji_motor_is_online(const dji_motor_t *m, uint32_t now_ms, uint32_t timeout_ms)
{
    dji_motor_fb_t fb;
    if (m == NULL)
    {
        return 0u;
    }
    dji_motor_read_fb(m, &fb);
    return (uint8_t)(fb.rx_frames != 0u && robot_elapsed_ms(now_ms, fb.last_rx_ms) <= timeout_ms);
}

void dji_motor_pack_group(const int16_t slot_currents[4], uint8_t estop, uint8_t out_data[8])
{
    uint8_t i;
    if (out_data == NULL)
    {
        return;
    }
    if (estop != 0u || slot_currents == NULL)
    {
        memset(out_data, 0, 8u);
        return;
    }
    for (i = 0u; i < 4u; i++)
    {
        uint16_t raw = (uint16_t)slot_currents[i];
        out_data[i * 2u] = (uint8_t)(raw >> 8);
        out_data[i * 2u + 1u] = (uint8_t)(raw & 0xFFu);
    }
}

#if !defined(ROBOT_HOST_TEST)
uint8_t dji_motor_send_group(bsp_can_bus_t bus, uint16_t std_id, const int16_t slot_currents[4])
{
    uint8_t data[8];
    uint8_t estop = robot_estop_is_latched();
    dji_motor_pack_group(slot_currents, estop, data);
    return bsp_can_send_std(bus, std_id, data, 8u);
}
#endif
