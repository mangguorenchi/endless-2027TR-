#ifndef MODULES_ALGO_PID_H
#define MODULES_ALGO_PID_H

#include <stdint.h>

typedef enum
{
    PID_Position    = 0,
    PID_Incremental = 1
} pidSt;

typedef struct
{
    pidSt mode;
    float kp;
    float ki;
    float kd;
    float kf;

    float MaxOutput;
    float IntegralLimit;
    float IntegralSeparate;
    float DeadBand;
    float Max_Err;

    float target[3];
    float measure[3];
    float err[3];

    float pout;
    float iout;
    float dout;
    float fout;
    float output;
    float last_output;

    uint8_t first_flag;
    uint8_t d_on_measure; /* 1=测量微分，0=误差微分 */
} PID_T;

/* 夹爪/抬升共用速度环（rad/s 输入、防饱和回退，数值行为与原 gripper.c 完全一致） */
typedef struct
{
    float integral;
    float pre_error;
} mech_speed_pid_t;

void LimitMax(float *input, float max);

void pid_param_init(PID_T *pid,
                    pidSt mode,
                    float maxOutput,
                    float integralLimit,
                    float IntegralSeparate,
                    float deadband,
                    float max_err,
                    float kp,
                    float ki,
                    float kd);

void pid_fast_init(PID_T *pid, float maxOutput, float kp, float ki, float kd);
void pid_reset(PID_T *pid);
float pid_calc(PID_T *pid, float target, float measure);
float pid_calc_by_error(PID_T *pid, float error);

void mech_speed_pid_reset(mech_speed_pid_t *pid, float pre_error);
float mech_speed_pid_step(mech_speed_pid_t *pid,
                          float target_radps,
                          float measure_radps,
                          float kp,
                          float ki,
                          float kd,
                          float dt_s,
                          float out_limit,
                          float integral_limit_ratio);

#endif /* MODULES_ALGO_PID_H */
