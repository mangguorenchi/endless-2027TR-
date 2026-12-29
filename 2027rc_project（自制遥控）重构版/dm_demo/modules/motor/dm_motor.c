#include "dm_motor.h"
#include "robot_bus.h"
#include "robot_crit.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float dm_clamp(float x, float lo, float hi)
{
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

static uint16_t dm_encode(float x, float max_val, uint16_t center, uint16_t top)
{
    float v = x / max_val * (float)(top - center) + (float)center;
    return (uint16_t)dm_clamp(v, 0.0f, (float)top);
}

static uint8_t dm_send_raw(dm_motor_t *m, const uint8_t *data, uint8_t len)
{
    uint8_t ok;
    if (m == NULL || m->tx_fn == NULL || data == NULL)
    {
        return 0u;
    }
    ok = m->tx_fn(m->bus, m->tx_id, data, len, m->tx_ctx);
    if (ok != 0u)
    {
        m->tx_cnt++;
    }
    else
    {
        m->err_cnt++;
    }
    return ok;
}

static uint8_t dm_send_special(dm_motor_t *m, uint8_t cmd)
{
    uint8_t data[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0u};
    data[7] = cmd;
    return dm_send_raw(m, data, 8u);
}

void dm_motor_init(dm_motor_t *m,
                   bsp_can_bus_t bus,
                   uint8_t can_id,
                   dm_motor_tx_fn_t tx_fn,
                   void *tx_ctx,
                   daemon_t *daemon)
{
    if (m == NULL)
    {
        return;
    }
    memset(m, 0, sizeof(*m));
    if (can_id == 0u || can_id > 15u)
    {
        return;
    }
    m->bus = bus;
    m->can_id = can_id;
    m->tx_fn = tx_fn;
    m->tx_ctx = tx_ctx;
    m->daemon = daemon;
    dm_motor_set_mode(m, DM_MODE_ANGLE_OMEGA);
}

void dm_motor_set_mode(dm_motor_t *m, dm_motor_mode_t mode)
{
    if (m == NULL)
    {
        return;
    }
    if (mode != DM_MODE_MIT && mode != DM_MODE_ANGLE_OMEGA && mode != DM_MODE_OMEGA)
    {
        return;
    }
    m->mode = mode;
    m->tx_id = (uint16_t)((uint16_t)mode + m->can_id);
}

uint8_t dm_motor_enable(dm_motor_t *m)
{
    if (robot_estop_is_latched() != 0u)
    {
        (void)dm_send_special(m, 0xFDu);
        return 0u;
    }
    return dm_send_special(m, 0xFCu);
}

uint8_t dm_motor_disable(dm_motor_t *m)
{
    return dm_send_special(m, 0xFDu);
}

uint8_t dm_motor_clear_error(dm_motor_t *m)
{
    return dm_send_special(m, 0xFBu);
}

uint8_t dm_motor_save_zero(dm_motor_t *m)
{
    return dm_send_special(m, 0xFEu);
}

uint8_t dm_motor_send_angle_omega(dm_motor_t *m, float pos_rad, float vel_radps)
{
    uint8_t data[8];
    if (robot_estop_is_latched() != 0u)
    {
        (void)dm_send_special(m, 0xFDu);
        return 0u;
    }
    if (m == NULL || m->mode != DM_MODE_ANGLE_OMEGA ||
        !isfinite(pos_rad) || !isfinite(vel_radps) ||
        m->angle_max_rad <= 0.0f || m->omega_max_radps <= 0.0f)
    {
        return 0u;
    }
    pos_rad = dm_clamp(pos_rad, -m->angle_max_rad, m->angle_max_rad);
    vel_radps = dm_clamp(fabsf(vel_radps), 0.0f, m->omega_max_radps);
    memcpy(data, &pos_rad, sizeof(float));
    memcpy(data + 4, &vel_radps, sizeof(float));
    return dm_send_raw(m, data, 8u);
}

uint8_t dm_motor_send_omega(dm_motor_t *m, float vel_radps)
{
    uint8_t data[4];
    if (robot_estop_is_latched() != 0u)
    {
        (void)dm_send_special(m, 0xFDu);
        return 0u;
    }
    if (m == NULL || m->mode != DM_MODE_OMEGA || !isfinite(vel_radps) || m->omega_max_radps <= 0.0f)
    {
        return 0u;
    }
    vel_radps = dm_clamp(vel_radps, -m->omega_max_radps, m->omega_max_radps);
    memcpy(data, &vel_radps, sizeof(float));
    return dm_send_raw(m, data, 4u);
}

uint8_t dm_motor_send_mit(dm_motor_t *m,
                          float pos_rad,
                          float vel_radps,
                          float kp,
                          float kd,
                          float torque_nm)
{
    uint8_t data[8];
    uint16_t p, v, t, k_p, k_d;
    if (robot_estop_is_latched() != 0u)
    {
        (void)dm_send_special(m, 0xFDu);
        return 0u;
    }
    if (m == NULL || m->mode != DM_MODE_MIT ||
        !isfinite(pos_rad) || !isfinite(vel_radps) || !isfinite(kp) ||
        !isfinite(kd) || !isfinite(torque_nm) ||
        m->angle_max_rad <= 0.0f || m->omega_max_radps <= 0.0f || m->torque_max_nm <= 0.0f)
    {
        return 0u;
    }
    p = dm_encode(pos_rad, m->angle_max_rad, 0x7FFFu, 65535u);
    v = dm_encode(vel_radps, m->omega_max_radps, 0x7FFu, 4095u);
    t = dm_encode(torque_nm, m->torque_max_nm, 0x7FFu, 4095u);
    k_p = dm_encode(dm_clamp(kp, 0.0f, 500.0f), 500.0f, 0u, 4095u);
    k_d = dm_encode(dm_clamp(kd, 0.0f, 5.0f), 5.0f, 0u, 4095u);
    data[0] = (uint8_t)(p >> 8);
    data[1] = (uint8_t)p;
    data[2] = (uint8_t)(v >> 4);
    data[3] = (uint8_t)((v << 4) | (k_p >> 8));
    data[4] = (uint8_t)k_p;
    data[5] = (uint8_t)(k_d >> 4);
    data[6] = (uint8_t)((k_d << 4) | (t >> 8));
    data[7] = (uint8_t)t;
    return dm_send_raw(m, data, 8u);
}

void dm_motor_on_rx(const bsp_can_rx_frame_t *frame, void *ctx)
{
    dm_motor_t *m = (dm_motor_t *)ctx;
    dm_motor_fb_t f;
    uint16_t raw, vel, torque;
    int32_t delta;
    uint32_t irq;

    if (m == NULL || frame == NULL || m->can_id == 0u)
    {
        return;
    }
    if (frame->is_ext != 0u || frame->dlc != 8u ||
        (frame->id != 0u && frame->id != m->can_id) ||
        (frame->data[0] & 0x0Fu) != m->can_id)
    {
        return;
    }

    irq = robot_irq_save();
    f = m->fb;
    raw = (uint16_t)(((uint16_t)frame->data[1] << 8) | frame->data[2]);
    if (f.initialized != 0u)
    {
        delta = (int32_t)raw - (int32_t)f.pre_encoder;
        if (delta < -32768)
        {
            f.total_round++;
        }
        else if (delta > 32768)
        {
            f.total_round--;
        }
    }
    f.initialized = 1u;
    f.raw_encoder = raw;
    f.pre_encoder = raw;
    f.total_encoder = f.total_round * 65536 + (int32_t)raw - 32767;
    f.pos_rad = (float)f.total_encoder / 65535.0f * m->angle_max_rad * 2.0f;
    vel = (uint16_t)(((uint16_t)frame->data[3] << 4) | (frame->data[4] >> 4));
    torque = (uint16_t)(((uint16_t)(frame->data[4] & 0x0Fu) << 8) | frame->data[5]);
    f.vel_radps = ((float)vel - 2047.0f) / 2048.0f * m->omega_max_radps;
    f.torque_nm = ((float)torque - 2047.0f) / 2048.0f * m->torque_max_nm;
    f.status = frame->data[0] >> 4;
    f.temp_mos_c = frame->data[6];
    f.temp_rotor_c = frame->data[7];
    f.rx_cnt++;
    f.last_rx_tick = frame->tick_ms;
    m->fb = f;
    robot_irq_restore(irq);

    if (m->daemon != NULL)
    {
        daemon_reload(m->daemon, frame->tick_ms);
    }
}

void dm_motor_read_fb(const dm_motor_t *m, dm_motor_fb_t *out)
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
