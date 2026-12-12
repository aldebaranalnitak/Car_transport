#include "wheel_speed_control.h"

#include "pid.h"
#include "wheel_feedback.h"
#include "../Config/drive_config.h"

/* 落地初调参数；积分用于补偿电池、地面和负载造成的持续误差。 */
#define WHEEL_SPEED_KP                    (8.0f)
#define WHEEL_SPEED_KI                    (0.5f)
#define WHEEL_SPEED_KD                    (0.0f)
#define WHEEL_SPEED_INTEGRAL_LIMIT        (1200.0f)
#define WHEEL_SPEED_PID_CORRECTION_LIMIT  (1400.0f)
#define WHEEL_SPEED_PWM_LIMIT             (6000.0f)
#define WHEEL_SPEED_DT_S                  ((float)WHEEL_FEEDBACK_PERIOD_MS / 1000.0f)

/* 落地滚动标定：PWM = 负载补偿 + 速度系数 * |目标速度|。 */
#define LEFT_PWM_OFFSET              (1220.0f)
#define LEFT_PWM_PER_MM_S            (8.85f)
#define RIGHT_PWM_OFFSET             (1145.0f)
#define RIGHT_PWM_PER_MM_S           (9.35f)

/* 静止起步需要更高转矩；轮速建立后立即退出启动补偿。 */
#define WHEEL_STARTUP_PWM            (5000.0f)
#define WHEEL_STARTUP_EXIT_MM_S      (60.0f)

static pid_ctrl_t s_left_pid;
static pid_ctrl_t s_right_pid;
static wheel_speed_control_status_t s_status;
static bool s_left_startup;
static bool s_right_startup;

static bool WheelSpeedControl_ShouldReset(float old_target, float new_target)
{
    /* 从正/负目标进入零速，或直接反向时，丢弃旧方向的 PID 状态。 */
    return (((old_target > 0.0f) && (new_target <= 0.0f)) ||
            ((old_target < 0.0f) && (new_target >= 0.0f)));
}

static bool WheelSpeedControl_ShouldStart(float old_target, float new_target)
{
    return (((old_target == 0.0f) && (new_target != 0.0f)) ||
            ((old_target > 0.0f) && (new_target < 0.0f)) ||
            ((old_target < 0.0f) && (new_target > 0.0f)));
}

static float WheelSpeedControl_ApplyStartup(float target_mm_s,
                                            float actual_mm_s,
                                            float output,
                                            bool *startup)
{
    bool speed_established;

    if ((startup == 0) || !(*startup)) {
        return output;
    }

    speed_established = (((target_mm_s > 0.0f) &&
                          (actual_mm_s >= WHEEL_STARTUP_EXIT_MM_S)) ||
                         ((target_mm_s < 0.0f) &&
                          (actual_mm_s <= -WHEEL_STARTUP_EXIT_MM_S)));
    if (speed_established) {
        *startup = false;
        return output;
    }

    if ((target_mm_s > 0.0f) && (output < WHEEL_STARTUP_PWM)) {
        return WHEEL_STARTUP_PWM;
    }
    if ((target_mm_s < 0.0f) && (output > -WHEEL_STARTUP_PWM)) {
        return -WHEEL_STARTUP_PWM;
    }
    return output;
}

static int16_t WheelSpeedControl_ToPwm(float output)
{
    if (output > WHEEL_SPEED_PWM_LIMIT) {
        output = WHEEL_SPEED_PWM_LIMIT;
    } else if (output < -WHEEL_SPEED_PWM_LIMIT) {
        output = -WHEEL_SPEED_PWM_LIMIT;
    }

    /* 前馈与 PID 修正相加后统一限幅，再转换为电机驱动计数。 */
    return (int16_t)output;
}

static float WheelSpeedControl_Feedforward(float target_mm_s,
                                           float offset,
                                           float pwm_per_mm_s)
{
    if (target_mm_s > 0.0f) {
        return offset + pwm_per_mm_s * target_mm_s;
    }
    if (target_mm_s < 0.0f) {
        return -(offset + pwm_per_mm_s * (-target_mm_s));
    }
    return 0.0f;
}

void WheelSpeedControl_Init(void)
{
    PID_Init(&s_left_pid,
             WHEEL_SPEED_KP, WHEEL_SPEED_KI, WHEEL_SPEED_KD,
             WHEEL_SPEED_INTEGRAL_LIMIT,
             WHEEL_SPEED_PID_CORRECTION_LIMIT);
    PID_Init(&s_right_pid,
             WHEEL_SPEED_KP, WHEEL_SPEED_KI, WHEEL_SPEED_KD,
             WHEEL_SPEED_INTEGRAL_LIMIT,
             WHEEL_SPEED_PID_CORRECTION_LIMIT);

    s_status.left.target_mm_s = 0.0f;
    s_status.left.actual_mm_s = 0.0f;
    s_status.left.pwm_command = 0;
    s_status.right.target_mm_s = 0.0f;
    s_status.right.actual_mm_s = 0.0f;
    s_status.right.pwm_command = 0;
    s_status.enabled = false;
    s_left_startup = false;
    s_right_startup = false;

    Motor_Stop(MOTOR_STOP_COAST);
}

void WheelSpeedControl_SetTarget(float left_mm_s, float right_mm_s)
{
    if (WheelSpeedControl_ShouldStart(s_status.left.target_mm_s, left_mm_s)) {
        s_left_startup = true;
    } else if (left_mm_s == 0.0f) {
        s_left_startup = false;
    }
    if (WheelSpeedControl_ShouldStart(s_status.right.target_mm_s, right_mm_s)) {
        s_right_startup = true;
    } else if (right_mm_s == 0.0f) {
        s_right_startup = false;
    }

    if (WheelSpeedControl_ShouldReset(s_status.left.target_mm_s, left_mm_s)) {
        PID_Reset(&s_left_pid);
    }
    if (WheelSpeedControl_ShouldReset(s_status.right.target_mm_s, right_mm_s)) {
        PID_Reset(&s_right_pid);
    }

    s_status.left.target_mm_s = left_mm_s;
    s_status.right.target_mm_s = right_mm_s;
    s_status.enabled = true;
}

void WheelSpeedControl_Update20ms(void)
{
    wheel_feedback_t feedback;
    float left_output;
    float right_output;

    WheelFeedback_Get(&feedback);
    s_status.left.actual_mm_s = feedback.left.speed_mm_s;
    s_status.right.actual_mm_s = feedback.right.speed_mm_s;

    if (!s_status.enabled) {
        s_status.left.pwm_command = 0;
        s_status.right.pwm_command = 0;
        return;
    }

    left_output = WheelSpeedControl_Feedforward(s_status.left.target_mm_s,
                                                LEFT_PWM_OFFSET,
                                                LEFT_PWM_PER_MM_S);
    left_output += PID_Compute(&s_left_pid,
                               s_status.left.target_mm_s,
                               s_status.left.actual_mm_s,
                               WHEEL_SPEED_DT_S);
    right_output = WheelSpeedControl_Feedforward(s_status.right.target_mm_s,
                                                 RIGHT_PWM_OFFSET,
                                                 RIGHT_PWM_PER_MM_S);
    right_output += PID_Compute(&s_right_pid,
                                s_status.right.target_mm_s,
                                s_status.right.actual_mm_s,
                                WHEEL_SPEED_DT_S);

    left_output = WheelSpeedControl_ApplyStartup(s_status.left.target_mm_s,
                                                 s_status.left.actual_mm_s,
                                                 left_output,
                                                 &s_left_startup);
    right_output = WheelSpeedControl_ApplyStartup(s_status.right.target_mm_s,
                                                  s_status.right.actual_mm_s,
                                                  right_output,
                                                  &s_right_startup);

    s_status.left.pwm_command = WheelSpeedControl_ToPwm(left_output);
    s_status.right.pwm_command = WheelSpeedControl_ToPwm(right_output);
    Motor_SetCommand(s_status.left.pwm_command, s_status.right.pwm_command);
}

void WheelSpeedControl_Stop(motor_stop_mode_t mode)
{
    s_status.left.target_mm_s = 0.0f;
    s_status.right.target_mm_s = 0.0f;
    s_status.left.pwm_command = 0;
    s_status.right.pwm_command = 0;
    s_status.enabled = false;
    s_left_startup = false;
    s_right_startup = false;

    PID_Reset(&s_left_pid);
    PID_Reset(&s_right_pid);
    Motor_Stop(mode);
}

void WheelSpeedControl_GetStatus(wheel_speed_control_status_t *out)
{
    if (out != 0) {
        *out = s_status;
    }
}
