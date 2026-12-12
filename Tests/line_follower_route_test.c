#include "line_follower_route_test.h"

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

#define LINE_ROUTE_TEST_TARGET_MM             (1000000.0f)
#define LINE_ROUTE_TEST_CRUISE_MM_S           (300.0f)
#define LINE_ROUTE_TEST_CURVE_MM_S            (220.0f)
#define LINE_ROUTE_TEST_APPROACH_MM_S         (100.0f)
#define LINE_ROUTE_TEST_DECEL_MM              (300.0f)
#define LINE_ROUTE_TEST_BRAKE_LEAD_MM         (10.0f)
#define LINE_ROUTE_TEST_OVERRUN_MM            (50.0f)
#define LINE_ROUTE_TEST_LINE_LOSS_GRACE_MS    (100U)

static const line_route_t s_test_route = {
    .target_distance_mm = LINE_ROUTE_TEST_TARGET_MM,
    .cruise_speed_mm_s = LINE_ROUTE_TEST_CRUISE_MM_S,
    .curve_speed_mm_s = LINE_ROUTE_TEST_CURVE_MM_S,
    .approach_speed_mm_s = LINE_ROUTE_TEST_APPROACH_MM_S,
    .decel_distance_mm = LINE_ROUTE_TEST_DECEL_MM,
    .brake_lead_mm = LINE_ROUTE_TEST_BRAKE_LEAD_MM,
    .marker_arm_distance_mm = 0.0f,
    .overrun_distance_mm = LINE_ROUTE_TEST_OVERRUN_MM,
    .line_loss_grace_ms = LINE_ROUTE_TEST_LINE_LOSS_GRACE_MS,
    .route_timeout_ms = 0U,
    .marker_confirm_samples = 0U,
    .finish_mode = LINE_FINISH_BY_DISTANCE,
};

static line_follower_state_t s_test_state;

static void LineFollowerRouteTest_Stop(const char *reason)
{
    WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);
    LineFollower_Reset();
    s_test_state = LINE_FOLLOWER_IDLE;

    if (reason != 0) {
        UART_SendString_Debug(reason);
    }
}

static void LineFollowerRouteTest_Start(uint32_t now_ms)
{
    int16_t deviation = LineSensor_GetDeviation();

    if (!LineSensor_IsCommunicationHealthy() ||
        (deviation == LINE_SENSOR_DEVIATION_LOST)) {
        UART_SendString_Debug(
            "START REJECTED: line sensor is not ready\r\n");
        return;
    }

    WheelSpeedControl_Stop(MOTOR_STOP_COAST);
    WheelFeedback_ResetOdometer();

    if (!LineFollower_Start(&s_test_route, now_ms)) {
        UART_SendString_Debug("START REJECTED: invalid route\r\n");
        return;
    }

    s_test_state = LINE_FOLLOWER_RUNNING;
    UART_Printf_Debug(
        "CONTINUOUS LINE FOLLOW START target=%.0fmm speed=%.0fmm/s\r\n",
        s_test_route.target_distance_mm,
        s_test_route.cruise_speed_mm_s);
}

static void LineFollowerRouteTest_UpdateControl(uint32_t now_ms)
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
    input.finish_marker_detected = false;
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

    if (new_state == LINE_FOLLOWER_ARRIVED) {
        UART_SendString_Debug("ROUTE COMPLETE: motor braked\r\n");
    } else if (new_state == LINE_FOLLOWER_FAULT_LINE) {
        UART_SendString_Debug("FAULT: line lost, motor braked\r\n");
    } else {
        UART_SendString_Debug("FAULT: route controller, motor braked\r\n");
    }
}

static void LineFollowerRouteTest_PrintStatus(void)
{
    line_follower_status_t follower;
    wheel_speed_control_status_t speed;
    uint8_t mask = LineSensor_GetMask();

    LineFollower_GetStatus(&follower);
    WheelSpeedControl_GetStatus(&speed);

    UART_Printf_Debug(
        "ST=%u L=%u M=%02X D=%d F=%.2f C=%.2f B=%.0f S=%.0f "
        "TL=%.0f AL=%.0f TR=%.0f AR=%.0f loss=%lu\r\n",
        (unsigned int)follower.state,
        LineSensor_IsCommunicationHealthy() ? 1U : 0U,
        (unsigned int)mask,
        follower.deviation,
        follower.filtered_deviation,
        follower.curve_level,
        follower.base_speed_mm_s,
        follower.steering_mm_s,
        speed.left.target_mm_s,
        speed.left.actual_mm_s,
        speed.right.target_mm_s,
        speed.right.actual_mm_s,
        (unsigned long)follower.line_loss_ms);
}

void LineFollowerRouteTest_init(void)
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

    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_LINE_SENSOR_INST_INT_IRQN);
    __enable_irq();

    UART_SendString_Debug("\r\nContinuous line-following test 26\r\n");
    UART_SendString_Debug("Press S2 to start; press S2 again to brake\r\n");
    UART_SendString_Debug("Line loss for 100 ms also brakes the vehicle\r\n");
}

void LineFollowerRouteTest_run(void)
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
                LineFollowerRouteTest_Stop(
                    "STOPPED BY S2: motor braked\r\n");
            } else {
                LineFollowerRouteTest_Start(now_ms);
            }
        }

        if (s_test_state == LINE_FOLLOWER_RUNNING) {
            LineFollowerRouteTest_UpdateControl(now_ms);
        }
    }

    if (SystemTick_Take100ms() &&
        (s_test_state != LINE_FOLLOWER_IDLE)) {
        LineFollowerRouteTest_PrintStatus();
    }
}
