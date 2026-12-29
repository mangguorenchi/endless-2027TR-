#include "ramp.h"
#include <math.h>

float ramp_axis_step(float target, float current, float inc_step, float dec_step)
{
    if (target * current >= 0.0f && fabsf(target) >= fabsf(current))
    {
        if (target >= 0.0f)
        {
            current += inc_step;
            if (current > target)
            {
                current = target;
            }
        }
        else
        {
            current -= inc_step;
            if (current < target)
            {
                current = target;
            }
        }
    }
    else
    {
        if (current >= 0.0f)
        {
            current -= dec_step;
            if (current < target)
            {
                current = target;
            }
        }
        else
        {
            current += dec_step;
            if (current > target)
            {
                current = target;
            }
        }
    }
    return current;
}

int16_t ramp_i16_step(int16_t target, int16_t current, int16_t max_step)
{
    int32_t delta;
    if (max_step <= 0)
    {
        return target;
    }
    delta = (int32_t)target - (int32_t)current;
    if (delta > (int32_t)max_step)
    {
        delta = (int32_t)max_step;
    }
    else if (delta < -(int32_t)max_step)
    {
        delta = -(int32_t)max_step;
    }
    return (int16_t)((int32_t)current + delta);
}
