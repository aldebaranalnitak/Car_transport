#ifndef PID_H
#define PID_H

#include <stdint.h>

/* 通用位置式 PID 状态；每个控制对象必须使用独立实例。 */
typedef struct {
    float Kp;
    float Ki;
    float Kd;

    float integral_limit;
    float output_limit;

    float integral;
    float prev_error;
    float output;
    uint8_t has_prev_error;
} pid_ctrl_t;

/* 设置参数和限幅，并将控制器状态清零。 */
void PID_Init(pid_ctrl_t *pid,
              float kp, float ki, float kd,
              float integral_limit, float output_limit);

/* 清空积分、历史误差和输出，PID 参数保持不变。 */
void PID_Reset(pid_ctrl_t *pid);

/*
 * 执行一次 PID 计算。target/actual 使用调用者自己的同一单位，dt_s 为秒。
 * 返回值已按 output_limit 限幅；参数无效时返回 0。
 */
float PID_Compute(pid_ctrl_t *pid,
                  float target, float actual, float dt_s);

#endif /* PID_H */
