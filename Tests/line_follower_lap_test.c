#include "line_follower_lap_test.h"

#include <stdbool.h>
#include <stdint.h>

#include "../Button/button.h"
#include "../Comm/uart_comm.h"
#include "../Core/system_tick.h"
#include "../Motor/encoder.h"
#include "../Motor/motor.h"
#include "../Motor/wheel_feedback.h"
#include "../Motor/wheel_speed_control.h"
#include "../Tracker/line_follower.h"
#include "../Tracker/line_sensor.h"
#include "ti_msp_dl_config.h"

#define LAP_TEST_TARGET_MM                 (6142.0f)
#define LAP_TEST_CRUISE_MM_S               (300.0f)
#define LAP_TEST_CURVE_MM_S                (220.0f)
#define LAP_TEST_APPROACH_MM_S             (100.0f)
#define LAP_TEST_DECEL_MM                  (600.0f)
#define LAP_TEST_BRAKE_LEAD_MM             (50.0f)
#define LAP_TEST_MARKER_ARM_MM             (5000.0f)
#define LAP_TEST_OVERRUN_MM                (800.0f)
#define LAP_TEST_LINE_LOSS_GRACE_MS        (100U)
#define LAP_TEST_TIMEOUT_MS                (30000U)
#define LAP_TEST_MARKER_MIN_ACTIVE         (4U)
#define LAP_TEST_MARKER_CONFIRM_SAMPLES    (3U)

static const line_route_t s_lap_route = {
    .target_distance_mm = LAP_TEST_TARGET_MM,
    .cruise_speed_mm_s = LAP_TEST_CRUISE_MM_S,
    .curve_speed_mm_s = LAP_TEST_CURVE_MM_S,
    .approach_speed_mm_s = LAP_TEST_APPROACH_MM_S,
    .decel_distance_mm = LAP_TEST_DECEL_MM,
    .brake_lead_mm = LAP_TEST_BRAKE_LEAD_MM,
    .marker_arm_distance_mm = LAP_TEST_MARKER_ARM_MM,
    .overrun_distance_mm = LAP_TEST_OVERRUN_MM,
    .line_loss_grace_ms = LAP_TEST_LINE_LOSS_GRACE_MS,
    .route_timeout_ms = LAP_TEST_TIMEOUT_MS,
    .marker_confirm_samples = LAP_TEST_MARKER_CONFIRM_SAMPLES,
    .finish_mode = LINE_FINISH_BY_MARKER,
};

static line_follower_state_t s_test_state;
static uint32_t s_lap_start_ms;

static bool LineFollowerLapTest_IsMarkerDetected(void)
{
    return (LineSensor_GetActiveCount() >= LAP_TEST_MARKER_MIN_ACTIVE);
}

static void LineFollowerLapTest_StopByButton(uint32_t now_ms)
{
    wheel_feedback_t feedback;

    WheelFeedback_Get(&feedback);
    WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);
    LineFollower_Reset();
    s_test_state = LINE_FOLLOWER_IDLE;

    UART_Printf_Debug(
        "STOPPED BY S2 t=%.2fs dist=%.0fmm; return to A and press S2\r\n",
        (float)(now_ms - s_lap_start_ms) / 1000.0f,
        feedback.vehicle_distance_mm);
}

static void LineFollowerLapTest_Start(uint32_t now_ms)
{
    uint8_t active_count = LineSensor_GetActiveCount();
    int16_t deviation = LineSensor_GetDeviation();

    if (!LineSensor_IsCommunicationHealthy() ||
        (deviation == LINE_SENSOR_DEVIATION_LOST)) {
        UART_SendString_Debug(
            "START REJECTED: line sensor is not ready\r\n");
        return;
    }
    if (active_count < LAP_TEST_MARKER_MIN_ACTIVE) {
        UART_Printf_Debug(
            "START REJECTED: place vehicle at A (active=%u, need=%u)\r\n",
            (unsigned int)active_count,
            (unsigned int)LAP_TEST_MARKER_MIN_ACTIVE);
        return;
    }

    WheelSpeedControl_Stop(MOTOR_STOP_COAST);
    WheelFeedback_ResetOdometer();

    if (!LineFollower_Start(&s_lap_route, now_ms)) {
        WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);
        UART_SendString_Debug("START REJECTED: invalid lap route\r\n");
        return;
    }

    s_lap_start_ms = now_ms;
    s_test_state = LINE_FOLLOWER_RUNNING;
    UART_Printf_Debug(
        "LAP START target=%.0fmm cruise=%.0f curve=%.0f active=%u\r\n",
        s_lap_route.target_distance_mm,
        s_lap_route.cruise_speed_mm_s,
        s_lap_route.curve_speed_mm_s,
        (unsigned int)active_count);
}

static void LineFollowerLapTest_ReportTerminal(
    line_follower_state_t state)
{
    line_follower_status_t follower;

    LineFollower_GetStatus(&follower);

    if (state == LINE_FOLLOWER_ARRIVED) {
        UART_Printf_Debug(
            "LAP COMPLETE t=%.2fs dist=%.0fmm; press S2 to run again\r\n",
            (float)follower.elapsed_ms / 1000.0f,
            follower.distance_mm);
    } else if (state == LINE_FOLLOWER_FAULT_LINE) {
        UART_Printf_Debug(
            "FAULT LINE t=%.2fs dist=%.0fmm; motor braked\r\n",
            (float)follower.elapsed_ms / 1000.0f,
            follower.distance_mm);
    } else if (follower.elapsed_ms >= s_lap_route.route_timeout_ms) {
        UART_Printf_Debug(
            "FAULT TIMEOUT t=%.2fs dist=%.0fmm; motor braked\r\n",
            (float)follower.elapsed_ms / 1000.0f,
            follower.distance_mm);
    } else {
        UART_Printf_Debug(
            "FAULT OVERRUN t=%.2fs dist=%.0fmm; motor braked\r\n",
            (float)follower.elapsed_ms / 1000.0f,
            follower.distance_mm);
    }
}

static void LineFollowerLapTest_UpdateControl(uint32_t now_ms)
{
    line_follower_input_t input;
    line_follower_command_t command;
    wheel_feedback_t feedback;
    line_follower_state_t new_state;
    int16_t deviation = LineSensor_GetDeviation();

    WheelFeedback_Get(&feedback);

    input.deviation = deviation;
    input.line_valid = LineSensor_IsCommunicationHealthy() &&
                       (deviation != LINE_SENSOR_DEVIATION_LOST);
    input.finish_marker_detected =
        LineFollowerLapTest_IsMarkerDetected();
    input.distance_mm = feedback.vehicle_distance_mm;
    input.now_ms = now_ms;

    new_state = LineFollower_Update20ms(&input, &command);
    if (new_state == LINE_FOLLOWER_RUNNING) {
        WheelSpeedControl_SetTarget(command.left_target_mm_s,
                                    command.right_target_mm_s);
        WheelSpeedControl_Update20ms();
        return;
    }

    WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);
    s_test_state = new_state;
    LineFollowerLapTest_ReportTerminal(new_state);
}

static void LineFollowerLapTest_PrintStatus(void)
{
    line_follower_status_t follower;
    wheel_speed_control_status_t speed;
    uint8_t mask = LineSensor_GetMask();
    uint8_t active_count = LineSensor_GetActiveCount();

    LineFollower_GetStatus(&follower);
    WheelSpeedControl_GetStatus(&speed);

    UART_Printf_Debug(
        "ST=%u LK=%u M=%02X N=%u MK=%u ARM=%u O=%.0f D=%d F=%.2f C=%.2f S=%.0f\r\n",
        (unsigned int)follower.state,
        LineSensor_IsCommunicationHealthy() ? 1U : 0U,
        (unsigned int)mask,
        (unsigned int)active_count,
        (active_count >= LAP_TEST_MARKER_MIN_ACTIVE) ? 1U : 0U,
        follower.finish_marker_armed ? 1U : 0U,
        follower.distance_mm,
        follower.deviation,
        follower.filtered_deviation,
        follower.curve_level,
        follower.steering_mm_s);
    UART_Printf_Debug(
        "TL=%.0f AL=%.0f TR=%.0f AR=%.0f DROP=%lu\r\n",
        speed.left.target_mm_s,
        speed.left.actual_mm_s,
        speed.right.target_mm_s,
        speed.right.actual_mm_s,
        (unsigned long)UART_GetDroppedBytes_Debug());
}

void LineFollowerLapTest_init(void)
{
    SYSCFG_DL_init();

    Motor_Init();
    Encoder_Init();
    WheelFeedback_Init();
    WheelSpeedControl_Init();
    UART_Comm_Init();
    Button_Init();
    LineSensor_Init();
    LineFollower_Init();
    SystemTick_Init();

    s_test_state = LINE_FOLLOWER_IDLE;
    s_lap_start_ms = 0U;
    WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);

    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_LINE_SENSOR_INST_INT_IRQN);
    __enable_irq();

    UART_SendString_Debug("\r\nA-point single-lap line-following test 27\r\n");
    UART_SendString_Debug("Place vehicle at A, then press S2 to start\r\n");
    UART_SendString_Debug("Running S2 or line loss brakes the vehicle\r\n");
}

void LineFollowerLapTest_run(void)
{
    uint32_t now_ms = SystemTick_GetMilliseconds();

    Button_Update(now_ms);

    if (SystemTick_Take20ms()) {
        uint32_t button_events;

        LineSensor_Service(now_ms);
        WheelFeedback_Update20ms();
        button_events = Button_TakeEvents();

        if ((button_events & BUTTON_EVENT_S2_PRESSED) != 0U) {
            if (s_test_state == LINE_FOLLOWER_RUNNING) {
                LineFollowerLapTest_StopByButton(now_ms);
            } else {
                LineFollowerLapTest_Start(now_ms);
            }
        }

        if (s_test_state == LINE_FOLLOWER_RUNNING) {
            LineFollowerLapTest_UpdateControl(now_ms);
        }
    }

    if (SystemTick_Take100ms() &&
        (s_test_state == LINE_FOLLOWER_RUNNING)) {
        LineFollowerLapTest_PrintStatus();
    }
}
