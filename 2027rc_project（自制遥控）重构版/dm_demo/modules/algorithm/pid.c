#include "pid.h"
#include <math.h>
#include <stddef.h>

#define PID_NOW  0u
#define PID_LAST 1u
#define PID_PREV 2u

void LimitMax(float *input, float max)
{
    if (input == NULL)
    {
        return;
    }
    if (*input > max)
    {
        *input = max;
    }
    if (*input < -max)
    {
        *input = -max;
    }
}

void pid_param_init(PID_T *pid,
                    pidSt mode,
                    float maxOutput,
                    float integralLimit,
                    float IntegralSeparate,
                    float deadband,
                    float max_err,
                    float kp,
                    float ki,
                    float kd)
{
    if (pid == NULL)
    {
        return;
    }
    pid->mode = mode;
    pid->MaxOutput = maxOutput;
    pid->IntegralLimit = integralLimit;
    pid->IntegralSeparate = IntegralSeparate;
    pid->DeadBand = deadband;
    pid->Max_Err = max_err;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->kf = 0.0f;
    pid->d_on_measure = 0u;
    pid_reset(pid);
}

void pid_fast_init(PID_T *pid, float maxOutput, float kp, float ki, float kd)
{
    pid_param_init(pid, PID_Position, maxOutput, maxOutput / 8.0f, 0.0f, 0.0f, 0.0f, kp, ki, kd);
}

void pid_reset(PID_T *pid)
{
    uint8_t i;
    if (pid == NULL)
    {
        return;
    }
    for (i = 0u; i < 3u; i++)
    {
        pid->target[i] = 0.0f;
        pid->measure[i] = 0.0f;
        pid->err[i] = 0.0f;
    }
    pid->pout = 0.0f;
    pid->iout = 0.0f;
    pid->dout = 0.0f;
    pid->fout = 0.0f;
    pid->output = 0.0f;
    pid->last_output = 0.0f;
    pid->first_flag = 1u;
}

float pid_calc(PID_T *pid, float target, float measure)
{
    float abs_err;
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->measure[PID_NOW] = measure;
    pid->target[PID_NOW] = target;
    pid->err[PID_NOW] = pid->target[PID_NOW] - pid->measure[PID_NOW];
    abs_err = fabsf(pid->err[PID_NOW]);

    if (pid->first_flag == 1u)
    {
        pid->err[PID_LAST] = pid->err[PID_NOW];
        pid->err[PID_PREV] = pid->err[PID_NOW];
        pid->measure[PID_LAST] = pid->measure[PID_NOW];
        pid->measure[PID_PREV] = pid->measure[PID_NOW];
        pid->target[PID_LAST] = pid->target[PID_NOW];
        pid->target[PID_PREV] = pid->target[PID_NOW];
        pid->first_flag = 0u;
    }

    if (pid->Max_Err != 0.0f && abs_err > pid->Max_Err)
    {
        pid->output = 0.0f;
        return 0.0f;
    }

    if (pid->DeadBand != 0.0f && abs_err < pid->DeadBand)
    {
        pid->output = 0.0f;
        return 0.0f;
    }

    if (pid->mode == PID_Position)
    {
        pid->pout = pid->kp * pid->err[PID_NOW];

        if (pid->IntegralSeparate == 0.0f || abs_err < pid->IntegralSeparate)
        {
            pid->iout += pid->ki * pid->err[PID_NOW];
        }
        else
        {
            pid->iout = 0.0f;
        }
        LimitMax(&(pid->iout), pid->IntegralLimit);

        if (pid->d_on_measure != 0u)
        {
            pid->dout = pid->kd * (pid->measure[PID_LAST] - pid->measure[PID_NOW]);
        }
        else
        {
            pid->dout = pid->kd * (pid->err[PID_NOW] - pid->err[PID_LAST]);
        }

        pid->fout = pid->kf * (pid->target[PID_NOW] - pid->target[PID_LAST]);
        pid->output = pid->pout + pid->iout + pid->dout + pid->fout;
        LimitMax(&(pid->output), pid->MaxOutput);
        pid->last_output = pid->output;
    }
    else if (pid->mode == PID_Incremental)
    {
        pid->pout = pid->kp * (pid->err[PID_NOW] - pid->err[PID_LAST]);
        pid->iout = pid->ki * pid->err[PID_NOW];
        pid->dout = pid->kd * (pid->err[PID_NOW] - (2.0f * pid->err[PID_LAST]) + pid->err[PID_PREV]);
        pid->output = pid->last_output + (pid->pout + pid->iout + pid->dout);
        LimitMax(&(pid->output), pid->MaxOutput);
        pid->last_output = pid->output;
    }

    pid->err[PID_PREV] = pid->err[PID_LAST];
    pid->err[PID_LAST] = pid->err[PID_NOW];
    pid->measure[PID_PREV] = pid->measure[PID_LAST];
    pid->measure[PID_LAST] = pid->measure[PID_NOW];
    pid->target[PID_PREV] = pid->target[PID_LAST];
    pid->target[PID_LAST] = pid->target[PID_NOW];

    return pid->output;
}

float pid_calc_by_error(PID_T *pid, float error)
{
    return -pid_calc(pid, 0.0f, error);
}

void mech_speed_pid_reset(mech_speed_pid_t *pid, float pre_error)
{
    if (pid == NULL)
    {
        return;
    }
    pid->integral = 0.0f;
    pid->pre_error = pre_error;
}

float mech_speed_pid_step(mech_speed_pid_t *pid,
                          float target_radps,
                          float measure_radps,
                          float kp,
                          float ki,
                          float kd,
                          float dt_s,
                          float out_limit,
                          float integral_limit_ratio)
{
    float error;
    float prev_integral;
    float i_limit;
    float output;

    if (pid == NULL || dt_s <= 0.0f || out_limit <= 0.0f)
    {
        return 0.0f;
    }

    error = target_radps - measure_radps;
    prev_integral = pid->integral;
    if (ki > 0.0f)
    {
        i_limit = (integral_limit_ratio * out_limit) / ki;
        if (pid->integral > i_limit)
        {
            pid->integral = i_limit;
        }
        if (pid->integral < -i_limit)
        {
            pid->integral = -i_limit;
        }
        pid->integral += dt_s * error;
    }

    output = kp * error + ki * pid->integral + kd * (error - pid->pre_error) / dt_s;
    pid->pre_error = error;

    if (output > out_limit)
    {
        output = out_limit;
    }
    else if (output < -out_limit)
    {
        output = -out_limit;
    }

    if ((output >= out_limit && error > 0.0f) || (output <= -out_limit && error < 0.0f))
    {
        pid->integral = prev_integral;
    }
    return output;
}
