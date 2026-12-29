#include "joystick.h"
#include <stddef.h>

static uint16_t joy_median3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b)
    {
        uint16_t t = a;
        a = b;
        b = t;
    }
    if (b > c)
    {
        uint16_t t = b;
        b = c;
        c = t;
    }
    if (a > b)
    {
        b = a;
    }
    return b;
}

static uint16_t joy_trimmed_mean(const uint16_t window[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT],
                                 uint8_t ch_idx,
                                 uint16_t *spread_out)
{
    uint16_t sorted[REMOTE_ADC_OVERSAMPLE];
    uint32_t sum = 0U;
    uint8_t i;
    uint8_t j;
    const uint8_t kept = (uint8_t)(REMOTE_ADC_OVERSAMPLE - 2U * REMOTE_ADC_TRIM_COUNT);

    for (i = 0U; i < REMOTE_ADC_OVERSAMPLE; i++)
    {
        uint16_t v = window[i][ch_idx];
        if (v > REMOTE_ADC_MAX_VALUE)
        {
            v = REMOTE_ADC_MAX_VALUE;
        }
        sorted[i] = v;
    }

    /* Insertion sort over 16 elements */
    for (i = 1U; i < REMOTE_ADC_OVERSAMPLE; i++)
    {
        uint16_t key = sorted[i];
        j = i;
        while (j > 0U && sorted[j - 1U] > key)
        {
            sorted[j] = sorted[j - 1U];
            j--;
        }
        sorted[j] = key;
    }

    if (spread_out != NULL)
    {
        *spread_out = (uint16_t)(sorted[REMOTE_ADC_OVERSAMPLE - 1U] - sorted[0]);
    }

    for (i = REMOTE_ADC_TRIM_COUNT; i < (REMOTE_ADC_OVERSAMPLE - REMOTE_ADC_TRIM_COUNT); i++)
    {
        sum += sorted[i];
    }

    return (uint16_t)((sum + (uint32_t)(kept / 2U)) / kept);
}

bool joy_cal_is_valid(const joy_axis_cal_t *cal)
{
    if (cal == NULL)
    {
        return false;
    }
    if (cal->max > REMOTE_ADC_MAX_VALUE)
    {
        return false;
    }
    if (cal->mid <= cal->min || cal->max <= cal->mid)
    {
        return false;
    }
    if ((uint16_t)(cal->mid - cal->min) < REMOTE_JOY_MIN_HALF_SPAN)
    {
        return false;
    }
    if ((uint16_t)(cal->max - cal->mid) < REMOTE_JOY_MIN_HALF_SPAN)
    {
        return false;
    }
    return true;
}

void joy_cal_set_default(joy_axis_cal_t *cal)
{
    if (cal == NULL)
    {
        return;
    }
    cal->min = REMOTE_JOY_DEFAULT_MIN;
    cal->mid = REMOTE_JOY_DEFAULT_MID;
    cal->max = REMOTE_JOY_DEFAULT_MAX;
}

uint16_t joystick_normalize_axis(uint16_t raw,
                                 const joy_axis_cal_t *cal,
                                 uint8_t invert,
                                 uint16_t deadzone)
{
    uint16_t clamped;
    int32_t diff;
    uint32_t out_x100;

    if (!joy_cal_is_valid(cal))
    {
        return REMOTE_JOY_NEUTRAL_X100;
    }

    clamped = raw;
    if (clamped < cal->min)
    {
        clamped = cal->min;
    }
    else if (clamped > cal->max)
    {
        clamped = cal->max;
    }

    diff = (int32_t)clamped - (int32_t)cal->mid;

    if (diff >= -(int32_t)deadzone && diff <= (int32_t)deadzone)
    {
        out_x100 = REMOTE_JOY_NEUTRAL_X100;
    }
    else if (diff > (int32_t)deadzone)
    {
        uint32_t half_span = (uint32_t)(cal->max - cal->mid);
        uint32_t eff_dz = (deadzone < half_span) ? (uint32_t)deadzone : 0U;
        uint32_t eff_span = half_span - eff_dz;
        uint32_t eff_diff = (uint32_t)diff - eff_dz;
        uint32_t delta = (eff_diff * REMOTE_JOY_NEUTRAL_X100 + (eff_span / 2U)) / eff_span;
        if (delta > REMOTE_JOY_NEUTRAL_X100)
        {
            delta = REMOTE_JOY_NEUTRAL_X100;
        }
        out_x100 = REMOTE_JOY_NEUTRAL_X100 + delta;
    }
    else
    {
        uint32_t half_span = (uint32_t)(cal->mid - cal->min);
        uint32_t eff_dz = (deadzone < half_span) ? (uint32_t)deadzone : 0U;
        uint32_t eff_span = half_span - eff_dz;
        uint32_t eff_diff = (uint32_t)(-diff) - eff_dz;
        uint32_t delta = (eff_diff * REMOTE_JOY_NEUTRAL_X100 + (eff_span / 2U)) / eff_span;
        if (delta > REMOTE_JOY_NEUTRAL_X100)
        {
            delta = REMOTE_JOY_NEUTRAL_X100;
        }
        out_x100 = REMOTE_JOY_NEUTRAL_X100 - delta;
    }

    if (invert != 0U)
    {
        out_x100 = REMOTE_JOY_MAX_X100 - out_x100;
    }

    if (out_x100 > REMOTE_JOY_MAX_X100)
    {
        out_x100 = REMOTE_JOY_MAX_X100;
    }
    return (uint16_t)out_x100;
}

void joystick_init(joystick_mgr_t *mgr, const joy_axis_cal_t cal_in[REMOTE_AXIS_COUNT])
{
    static const uint8_t k_adc_idx[REMOTE_AXIS_COUNT] = {
        REMOTE_AXIS_LX_ADC_IDX,
        REMOTE_AXIS_LY_ADC_IDX,
        REMOTE_AXIS_RX_ADC_IDX,
        REMOTE_AXIS_RY_ADC_IDX
    };
    static const uint8_t k_invert[REMOTE_AXIS_COUNT] = {
        REMOTE_AXIS_LX_INVERT,
        REMOTE_AXIS_LY_INVERT,
        REMOTE_AXIS_RX_INVERT,
        REMOTE_AXIS_RY_INVERT
    };
    uint8_t i;

    if (mgr == NULL)
    {
        return;
    }

    mgr->cal_step = 1U;
    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        joy_axis_t *ax = &mgr->axes[i];
        ax->adc_index = k_adc_idx[i];
        ax->invert = k_invert[i];

        if (cal_in != NULL && joy_cal_is_valid(&cal_in[i]))
        {
            ax->cal = cal_in[i];
        }
        else
        {
            joy_cal_set_default(&ax->cal);
        }

        ax->med_buf[0] = ax->cal.mid;
        ax->med_buf[1] = ax->cal.mid;
        ax->med_buf[2] = ax->cal.mid;
        ax->med_idx = 0U;
        ax->med_initialized = 0U;
        ax->ema_q4 = (uint16_t)(ax->cal.mid << 4);
        ax->raw_filtered = ax->cal.mid;
        ax->out_x100 = REMOTE_JOY_NEUTRAL_X100;
        ax->out_pct = 50U;
        ax->spike_count = 0U;

        mgr->cal_staging[i] = ax->cal;
    }
}

void joystick_update(joystick_mgr_t *mgr,
                     const uint16_t window[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT],
                     bool in_cal_page)
{
    uint8_t i;

    if (mgr == NULL || window == NULL)
    {
        return;
    }

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        joy_axis_t *ax = &mgr->axes[i];
        uint16_t spread = 0U;
        uint16_t trimmed = joy_trimmed_mean(window, ax->adc_index, &spread);
        uint16_t med;

        if (spread > REMOTE_ADC_SPIKE_SPREAD_TH)
        {
            ax->spike_count++;
        }

        if (ax->med_initialized == 0U)
        {
            ax->med_buf[0] = trimmed;
            ax->med_buf[1] = trimmed;
            ax->med_buf[2] = trimmed;
            ax->med_idx = 0U;
            ax->med_initialized = 1U;
            ax->ema_q4 = (uint16_t)(trimmed << 4);
            med = trimmed;
        }
        else
        {
            ax->med_buf[ax->med_idx] = trimmed;
            ax->med_idx = (uint8_t)((ax->med_idx + 1U) % 3U);
            med = joy_median3(ax->med_buf[0], ax->med_buf[1], ax->med_buf[2]);
            /* EMA with alpha = 0.5 in Q4 fixed-point */
            ax->ema_q4 = (uint16_t)(((uint32_t)ax->ema_q4 + ((uint32_t)med << 4) + 1U) >> 1);
        }

        ax->raw_filtered = (uint16_t)((ax->ema_q4 + 8U) >> 4);
        ax->out_x100 = joystick_normalize_axis(ax->raw_filtered,
                                               &ax->cal,
                                               ax->invert,
                                               REMOTE_JOY_DEADZONE);
        ax->out_pct = (uint8_t)((ax->out_x100 + 50U) / 100U);

        if (in_cal_page && mgr->cal_step == 2U)
        {
            if (ax->raw_filtered < mgr->cal_staging[i].min)
            {
                mgr->cal_staging[i].min = ax->raw_filtered;
            }
            if (ax->raw_filtered > mgr->cal_staging[i].max)
            {
                mgr->cal_staging[i].max = ax->raw_filtered;
            }
        }
    }
}

void joystick_cal_start_range(joystick_mgr_t *mgr)
{
    uint8_t i;

    if (mgr == NULL)
    {
        return;
    }

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        uint16_t cur = mgr->axes[i].raw_filtered;
        mgr->cal_staging[i].mid = cur;
        mgr->cal_staging[i].min = cur;
        mgr->cal_staging[i].max = cur;
    }
    mgr->cal_step = 2U;
}

bool joystick_cal_commit(joystick_mgr_t *mgr, joy_axis_cal_t committed_out[REMOTE_AXIS_COUNT])
{
    uint8_t i;

    if (mgr == NULL || mgr->cal_step != 2U)
    {
        if (mgr != NULL)
        {
            mgr->cal_step = 1U;
        }
        return false;
    }

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        if (!joy_cal_is_valid(&mgr->cal_staging[i]))
        {
            mgr->cal_step = 1U;
            return false;
        }
    }

    for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
    {
        mgr->axes[i].cal = mgr->cal_staging[i];
        if (committed_out != NULL)
        {
            committed_out[i] = mgr->cal_staging[i];
        }
    }

    mgr->cal_step = 1U;
    return true;
}

void joystick_cal_cancel(joystick_mgr_t *mgr)
{
    if (mgr == NULL)
    {
        return;
    }
    mgr->cal_step = 1U;
}
