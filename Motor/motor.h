#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* TIMA0 period configured by PWM_MOTOR in SysConfig. */
#define MOTOR_PWM_PERIOD    (8000)

typedef enum {
    MOTOR_STOP_COAST = 0,
    MOTOR_STOP_BRAKE,
} motor_stop_mode_t;

/* Call after SYSCFG_DL_init(). This module starts PWM_MOTOR in a safe state. */
void Motor_Init(void);

/*
 * Commands are in PWM timer counts and use the vehicle coordinate system:
 * positive drives a wheel forward, negative drives it backward. Values outside
 * [-MOTOR_PWM_PERIOD, MOTOR_PWM_PERIOD] are saturated. A zero command coasts.
 */
void Motor_SetCommand(int16_t left_pwm, int16_t right_pwm);

/* Explicitly select the AT8236 stop state for both wheels. */
void Motor_Stop(motor_stop_mode_t mode);

#endif /* MOTOR_H */
