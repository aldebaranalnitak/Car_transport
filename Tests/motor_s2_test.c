#include "motor_s2_test.h"

#include "../Comm/uart_comm.h"
#include "../Config/build_config.h"
#include "../Motor/motor.h"
#include "ti_msp_dl_config.h"

/* The project configures the CPU at 80 MHz; this is a 20 ms debounce delay. */
#define MOTOR_S2_TEST_DEBOUNCE_CYCLES (1600000U)

/* Keep the first suspended-wheel direction check at a modest drive level. */
#define MOTOR_S2_TEST_PWM             (1200)

#if (MOTOR_S2_TEST_PWM <= 0)
#error "MOTOR_S2_TEST_PWM must be positive"
#endif

#if (MOTOR_S2_TEST_PWM > MOTOR_PWM_PERIOD)
#error "MOTOR_S2_TEST_PWM must not exceed MOTOR_PWM_PERIOD"
#endif

static bool s2_stable_pressed;
static bool motor_running;

static bool MotorS2Test_IsS2Pressed(void)
{
    return (DL_GPIO_readPins(GPIO_SWITCH_S2_PORT,
                             GPIO_SWITCH_S2_S2_PIN) == 0U);
}

static void MotorS2Test_SetRunning(bool run)
{
    if (run == motor_running) {
        return;
    }

    motor_running = run;
    if (run) {
        Motor_SetCommand(MOTOR_S2_TEST_PWM, MOTOR_S2_TEST_PWM);
        UART_SendString_Debug("S2 pressed: both wheels +PWM\r\n");
    } else {
        Motor_Stop(MOTOR_STOP_COAST);
        UART_SendString_Debug("S2 released: motors coast\r\n");
    }
}

void MotorS2Test_init(void)
{
    SYSCFG_DL_init();

    /* PWM starts with both AT8236 inputs inactive, so the vehicle coasts. */
    Motor_Init();
    UART_Comm_Init();

    s2_stable_pressed = MotorS2Test_IsS2Pressed();
    motor_running = false;

    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    __enable_irq();

    UART_SendString_Debug("Motor S2 direction test\r\n");
    UART_Printf_Debug("Hold S2: L=R=+%d; release: coast\r\n",
                      MOTOR_S2_TEST_PWM);

    /* A button already held at reset is deliberately treated as a valid hold. */
    MotorS2Test_SetRunning(s2_stable_pressed);
}

void MotorS2Test_run(void)
{
    bool sampled_pressed = MotorS2Test_IsS2Pressed();

    if (sampled_pressed != s2_stable_pressed) {
        delay_cycles(MOTOR_S2_TEST_DEBOUNCE_CYCLES);
        sampled_pressed = MotorS2Test_IsS2Pressed();
        if (sampled_pressed != s2_stable_pressed) {
            s2_stable_pressed = sampled_pressed;
            MotorS2Test_SetRunning(s2_stable_pressed);
        }
    }
}
