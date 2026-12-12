#include "pid.h"

static float PID_Clamp(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

void PID_Init(pid_ctrl_t *pid,
              float kp, float ki, float kd,
              float integral_limit, float output_limit)
{
    if (pid == 0) {
        return;
    }

    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->integral_limit = (integral_limit >= 0.0f)
                              ? integral_limit : -integral_limit;
    pid->output_limit = (output_limit >= 0.0f)
                            ? output_limit : -output_limit;
    PID_Reset(pid);
}

void PID_Reset(pid_ctrl_t *pid)
{
    if (pid == 0) {
        return;
    }

    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
    pid->has_prev_error = 0U;
}

float PID_Compute(pid_ctrl_t *pid,
                  float target, float actual, float dt_s)
{
    float error;
    float proportional;
    float derivative = 0.0f;
    float candidate_integral;
    float candidate_output;
    float output;

    if ((pid == 0) || (dt_s <= 0.0f)) {
        return 0.0f;
    }

    error = target - actual;
    proportional = pid->Kp * error;

    /* 第一次计算没有历史误差，跳过微分可避免启动尖峰。 */
    if (pid->has_prev_error != 0U) {
        derivative = pid->Kd * (error - pid->prev_error) / dt_s;
    }

    candidate_integral = pid->integral + pid->Ki * error * dt_s;
    candidate_integral = PID_Clamp(candidate_integral, pid->integral_limit);
    candidate_output = proportional + candidate_integral + derivative;

    /*
     * 输出已饱和且误差还在推动同一方向时冻结积分；反向误差仍可消除积分。
     */
    if (!(((candidate_output > pid->output_limit) && (error > 0.0f)) ||
          ((candidate_output < -pid->output_limit) && (error < 0.0f)))) {
        pid->integral = candidate_integral;
    }

    output = proportional + pid->integral + derivative;
    output = PID_Clamp(output, pid->output_limit);

    pid->prev_error = error;
    pid->has_prev_error = 1U;
    pid->output = output;
    return output;
}
