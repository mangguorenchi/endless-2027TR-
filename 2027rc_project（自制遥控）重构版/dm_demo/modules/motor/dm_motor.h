#ifndef MODULES_MOTOR_DM_MOTOR_H
#define MODULES_MOTOR_DM_MOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "daemon.h"

typedef enum
{
    DM_MODE_MIT         = 0x000u,
    DM_MODE_ANGLE_OMEGA = 0x100u,
    DM_MODE_OMEGA       = 0x200u
} dm_motor_mode_t;

typedef struct
{
    uint16_t raw_encoder;
    uint16_t pre_encoder;
    int32_t total_round;
    int32_t total_encoder;
    float pos_rad;
    float vel_radps;
    float torque_nm;
    uint8_t status;         /* 0 失能，1 使能，>1 电机自报故障 */
    uint8_t temp_mos_c;
    uint8_t temp_rotor_c;
    uint8_t initialized;
    uint32_t rx_cnt;
    uint32_t last_rx_tick;
} dm_motor_fb_t;

typedef uint8_t (*dm_motor_tx_fn_t)(bsp_can_bus_t bus,
                                    uint16_t std_id,
                                    const uint8_t *data,
                                    uint8_t len,
                                    void *tx_ctx);

typedef struct
{
    bsp_can_bus_t bus;
    uint8_t can_id;         /* 1..15 */
    uint16_t tx_id;
    dm_motor_mode_t mode;
    float angle_max_rad;
    float omega_max_radps;
    float torque_max_nm;
    float current_max_a;
    dm_motor_fb_t fb;
    volatile uint32_t tx_cnt;
    volatile uint32_t err_cnt;
    dm_motor_tx_fn_t tx_fn;
    void *tx_ctx;
    daemon_t *daemon;
} dm_motor_t;

void dm_motor_init(dm_motor_t *m,
                   bsp_can_bus_t bus,
                   uint8_t can_id,
                   dm_motor_tx_fn_t tx_fn,
                   void *tx_ctx,
                   daemon_t *daemon);

void dm_motor_set_mode(dm_motor_t *m, dm_motor_mode_t mode);
void dm_motor_on_rx(const bsp_can_rx_frame_t *frame, void *ctx);
void dm_motor_read_fb(const dm_motor_t *m, dm_motor_fb_t *out);

uint8_t dm_motor_enable(dm_motor_t *m);
uint8_t dm_motor_disable(dm_motor_t *m);
uint8_t dm_motor_clear_error(dm_motor_t *m);
uint8_t dm_motor_save_zero(dm_motor_t *m);
uint8_t dm_motor_send_angle_omega(dm_motor_t *m, float pos_rad, float vel_radps);
uint8_t dm_motor_send_omega(dm_motor_t *m, float vel_radps);
uint8_t dm_motor_send_mit(dm_motor_t *m,
                          float pos_rad,
                          float vel_radps,
                          float kp,
                          float kd,
                          float torque_nm);

#endif /* MODULES_MOTOR_DM_MOTOR_H */
