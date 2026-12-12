#include "wheel_speed_control_uart_test.h"

#include <stdbool.h>
#include <stdint.h>

#include "../Comm/uart_comm.h"
#include "../Core/system_tick.h"
#include "../Motor/encoder.h"
#include "../Motor/motor.h"
#include "../Motor/wheel_feedback.h"
#include "../Motor/wheel_speed_control.h"
#include "ti_msp_dl_config.h"

#define WHEEL_SPEED_TEST_DEBOUNCE_SAMPLES (2U)
#define WHEEL_SPEED_TEST_STEP_DURATION_MS (5000U)
#define WHEEL_SPEED_TEST_STEP_COUNT        (3U)

/* 三段目标速度用于观察启动、稳态误差和阶梯响应。 */
static const float s_step_target_mm_s[WHEEL_SPEED_TEST_STEP_COUNT] = {
    100.0f,
    200.0f,
    350.0f
};

static bool s_s2_stable_pressed;
static bool s_s2_candidate_pressed;
static uint8_t s_s2_candidate_samples;
static bool s_test_running;
static uint8_t s_step_index;
static uint32_t s_step_start_ms;

static bool WheelSpeedControlUartTest_IsS2Pressed(void)
{
    return (DL_GPIO_readPins(GPIO_SWITCH_S2_PORT,
                             GPIO_SWITCH_S2_S2_PIN) == 0U);
}

static void WheelSpeedControlUartTest_Start(void)
{
    float target_mm_s = s_step_target_mm_s[0];

    s_test_running = true;
    s_step_index = 0U;
    s_step_start_ms = SystemTick_GetMilliseconds();
    WheelSpeedControl_Stop(MOTOR_STOP_COAST);
    WheelSpeedControl_SetTarget(target_mm_s, target_mm_s);

    UART_SendString_Debug("GROUND CLOSED LOOP TEST START\r\n");
    UART_Printf_Debug("STEP=1/%u target=%.1f mm/s duration=%lu ms\r\n",
                      WHEEL_SPEED_TEST_STEP_COUNT,
                      target_mm_s,
                      (unsigned long)WHEEL_SPEED_TEST_STEP_DURATION_MS);
}

static void WheelSpeedControlUartTest_UpdateSequence(void)
{
    uint32_t now_ms;
    uint32_t elapsed_ms;
    float target_mm_s;

    if (!s_test_running) {
        return;
    }

    now_ms = SystemTick_GetMilliseconds();
    elapsed_ms = now_ms - s_step_start_ms;
    if (elapsed_ms < WHEEL_SPEED_TEST_STEP_DURATION_MS) {
        return;
    }

    if ((uint8_t)(s_step_index + 1U) >= WHEEL_SPEED_TEST_STEP_COUNT) {
        s_test_running = false;
        WheelSpeedControl_Stop(MOTOR_STOP_COAST);
        UART_SendString_Debug("TEST COMPLETE: motors coast; press S2 to run again\r\n");
        return;
    }

    s_step_index++;
    s_step_start_ms += WHEEL_SPEED_TEST_STEP_DURATION_MS;
    target_mm_s = s_step_target_mm_s[s_step_index];
    WheelSpeedControl_SetTarget(target_mm_s, target_mm_s);
    UART_Printf_Debug("STEP=%u/%u target=%.1f mm/s duration=%lu ms\r\n",
                      (unsigned int)(s_step_index + 1U),
                      WHEEL_SPEED_TEST_STEP_COUNT,
                      target_mm_s,
                      (unsigned long)WHEEL_SPEED_TEST_STEP_DURATION_MS);
}

static void WheelSpeedControlUartTest_UpdateS2(void)
{
    bool pressed = WheelSpeedControlUartTest_IsS2Pressed();

    if (pressed != s_s2_candidate_pressed) {
        s_s2_candidate_pressed = pressed;
        s_s2_candidate_samples = 1U;
        return;
    }

    if (s_s2_candidate_samples < WHEEL_SPEED_TEST_DEBOUNCE_SAMPLES) {
        s_s2_candidate_samples++;
    }

    if ((s_s2_candidate_samples >= WHEEL_SPEED_TEST_DEBOUNCE_SAMPLES) &&
        (s_s2_stable_pressed != s_s2_candidate_pressed)) {
        s_s2_stable_pressed = s_s2_candidate_pressed;
        if (s_s2_stable_pressed) {
            if (s_test_running) {
                s_test_running = false;
                WheelSpeedControl_Stop(MOTOR_STOP_COAST);
                UART_SendString_Debug("TEST ABORTED BY S2: motors coast\r\n");
            } else {
                WheelSpeedControlUartTest_Start();
            }
        }
    }
}

void WheelSpeedControlUartTest_init(void)
{
    SYSCFG_DL_init();

    Motor_Init();
    Encoder_Init();
    WheelFeedback_Init();
    WheelSpeedControl_Init();
    UART_Comm_Init();
    SystemTick_Init();

    s_s2_stable_pressed = WheelSpeedControlUartTest_IsS2Pressed();
    s_s2_candidate_pressed = s_s2_stable_pressed;
    s_s2_candidate_samples = WHEEL_SPEED_TEST_DEBOUNCE_SAMPLES;
    s_test_running = false;
    s_step_index = 0U;
    s_step_start_ms = 0U;

    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    __enable_irq();

    UART_SendString_Debug("Ground wheel-speed closed-loop tune\r\n");
    UART_SendString_Debug("L/R 100 -> 200 -> 350 mm/s, 5 seconds each\r\n");
    UART_SendString_Debug("Press S2 again while running to abort and coast\r\n");
}

void WheelSpeedControlUartTest_run(void)
{
    if (SystemTick_Take20ms()) {
        WheelFeedback_Update20ms();
        WheelSpeedControlUartTest_UpdateS2();
        WheelSpeedControlUartTest_UpdateSequence();
        WheelSpeedControl_Update20ms();
    }

    if (SystemTick_Take100ms() && s_test_running) {
        wheel_speed_control_status_t status;
        uint32_t step_elapsed_ms = SystemTick_GetMilliseconds() - s_step_start_ms;

        WheelSpeedControl_GetStatus(&status);
        UART_Printf_Debug("S=%u/%u T=%4lu EN=%u "
                          "TL=%5.1f AL=%6.1f PL=%4d "
                          "TR=%5.1f AR=%6.1f PR=%4d\r\n",
                          (unsigned int)(s_step_index + 1U),
                          WHEEL_SPEED_TEST_STEP_COUNT,
                          (unsigned long)step_elapsed_ms,
                          status.enabled ? 1U : 0U,
                          status.left.target_mm_s,
                          status.left.actual_mm_s,
                          status.left.pwm_command,
                          status.right.target_mm_s,
                          status.right.actual_mm_s,
                          status.right.pwm_command);
    }
}
