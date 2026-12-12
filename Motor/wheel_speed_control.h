#ifndef WHEEL_SPEED_CONTROL_H
#define WHEEL_SPEED_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "motor.h"

typedef struct {
    float target_mm_s;
    float actual_mm_s;
    int16_t pwm_command;
} wheel_speed_status_t;

typedef struct {
    wheel_speed_status_t left;
    wheel_speed_status_t right;
    bool enabled;
} wheel_speed_control_status_t;

/* 在 Motor_Init() 和 WheelFeedback_Init() 后调用。 */
void WheelSpeedControl_Init(void);

/* 设置左右目标速度并启用闭环；单轮目标为 0 时仍主动保持零速。 */
void WheelSpeedControl_SetTarget(float left_mm_s, float right_mm_s);

/* 每 20 ms、且在 WheelFeedback_Update20ms() 之后调用。 */
void WheelSpeedControl_Update20ms(void);

/* 禁用闭环、清空 PID 状态，并按指定方式停止电机。 */
void WheelSpeedControl_Stop(motor_stop_mode_t mode);

/* 获取目标、实测速度、PWM 和使能状态的快照。 */
void WheelSpeedControl_GetStatus(wheel_speed_control_status_t *out);

#endif /* WHEEL_SPEED_CONTROL_H */
