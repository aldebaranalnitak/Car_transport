#include "motor.h"

#include "../Config/drive_config.h"
#include "ti_msp_dl_config.h"

#define MOTOR_LEFT_IN1_CHANNEL     GPIO_PWM_MOTOR_C0_IDX
#define MOTOR_LEFT_IN2_CHANNEL     GPIO_PWM_MOTOR_C1_IDX
#define MOTOR_RIGHT_IN1_CHANNEL    GPIO_PWM_MOTOR_C2_IDX
#define MOTOR_RIGHT_IN2_CHANNEL    GPIO_PWM_MOTOR_C3_IDX

static int16_t Motor_ClampCommand(int16_t command)
{
    if (command > MOTOR_PWM_PERIOD) {
        return MOTOR_PWM_PERIOD;
    }
    if (command < -MOTOR_PWM_PERIOD) {
        return -MOTOR_PWM_PERIOD;
    }
    return command;
}

static void Motor_SetCompare(uint32_t channel, uint16_t compare)
{
    DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, compare, channel);
}

static void Motor_SetWheelCommand(int16_t command,
                                  int8_t polarity,
                                  uint32_t in1_channel,
                                  uint32_t in2_channel)
{
    int16_t calibrated_command = (int16_t)(command * polarity);
    uint16_t magnitude;

    if (calibrated_command >= 0) {
        magnitude = (uint16_t)calibrated_command;
    } else {
        magnitude = (uint16_t)(-calibrated_command);
    }
    if (magnitude >= MOTOR_PWM_PERIOD) {
        magnitude = (uint16_t)(MOTOR_PWM_PERIOD - 1U);
    }

    if (calibrated_command > 0) {
        /*
         * PWM 为向下计数：另一输入保持高电平时，比较值越大，
         * 两个输入之间的有效占空比越大，因此直接使用命令幅值。
         */
        Motor_SetCompare(in1_channel, magnitude);
        Motor_SetCompare(in2_channel, MOTOR_PWM_PERIOD);
    } else if (calibrated_command < 0) {
        Motor_SetCompare(in1_channel, MOTOR_PWM_PERIOD);
        Motor_SetCompare(in2_channel, magnitude);
    } else {
        Motor_SetCompare(in1_channel, MOTOR_PWM_PERIOD);
        Motor_SetCompare(in2_channel, MOTOR_PWM_PERIOD);
    }
}

void Motor_Init(void)
{
    Motor_Stop(MOTOR_STOP_COAST);
    DL_TimerA_startCounter(PWM_MOTOR_INST);
}

void Motor_SetCommand(int16_t left_pwm, int16_t right_pwm)
{
    left_pwm = Motor_ClampCommand(left_pwm);
    right_pwm = Motor_ClampCommand(right_pwm);

    Motor_SetWheelCommand(left_pwm, MOTOR_LEFT_POLARITY,
                          MOTOR_LEFT_IN1_CHANNEL, MOTOR_LEFT_IN2_CHANNEL);
    Motor_SetWheelCommand(right_pwm, MOTOR_RIGHT_POLARITY,
                          MOTOR_RIGHT_IN1_CHANNEL, MOTOR_RIGHT_IN2_CHANNEL);
}

void Motor_Stop(motor_stop_mode_t mode)
{
    uint16_t compare = (mode == MOTOR_STOP_BRAKE) ? 0U : MOTOR_PWM_PERIOD;

    Motor_SetCompare(MOTOR_LEFT_IN1_CHANNEL, compare);
    Motor_SetCompare(MOTOR_LEFT_IN2_CHANNEL, compare);
    Motor_SetCompare(MOTOR_RIGHT_IN1_CHANNEL, compare);
    Motor_SetCompare(MOTOR_RIGHT_IN2_CHANNEL, compare);
}
