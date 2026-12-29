#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdbool.h>
#include <stdint.h>
#include "remote_config.h"

typedef struct
{
    uint16_t min;
    uint16_t mid;
    uint16_t max;
} joy_axis_cal_t;

typedef struct
{
    uint8_t adc_index;
    uint8_t invert;
    joy_axis_cal_t cal;
    uint16_t med_buf[3];
    uint8_t med_idx;
    uint8_t med_initialized;
    uint16_t ema_q4;
    uint16_t raw_filtered;
    uint16_t out_x100;     /* 0..10000 (0.00%..100.00%) */
    uint8_t out_pct;       /* 0..100 */
    uint32_t spike_count;
} joy_axis_t;

typedef struct
{
    joy_axis_t axes[REMOTE_AXIS_COUNT];
    joy_axis_cal_t cal_staging[REMOTE_AXIS_COUNT];
    uint8_t cal_step;      /* 1 = preview raw/mid, 2 = recording min/max */
} joystick_mgr_t;

bool joy_cal_is_valid(const joy_axis_cal_t *cal);
void joy_cal_set_default(joy_axis_cal_t *cal);

void joystick_init(joystick_mgr_t *mgr, const joy_axis_cal_t cal_in[REMOTE_AXIS_COUNT]);
void joystick_update(joystick_mgr_t *mgr,
                     const uint16_t window[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT],
                     bool in_cal_page);

/* Calibration workflow: isolated staging copy so active control is never corrupted */
void joystick_cal_start_range(joystick_mgr_t *mgr);
bool joystick_cal_commit(joystick_mgr_t *mgr, joy_axis_cal_t committed_out[REMOTE_AXIS_COUNT]);
void joystick_cal_cancel(joystick_mgr_t *mgr);

/* Helper exposed for unit testing */
uint16_t joystick_normalize_axis(uint16_t raw,
                                 const joy_axis_cal_t *cal,
                                 uint8_t invert,
                                 uint16_t deadzone);

#endif /* JOYSTICK_H */
