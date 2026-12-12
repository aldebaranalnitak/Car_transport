#include "Config/build_config.h"

#if BOARD_IO_TEST_MODE == 0

#include "app_main.h"
#include "system_tick.h"
#include "../Button/button.h"
#include "../Comm/uart_comm.h"
#include "../Motor/encoder.h"
#include "../Motor/wheel_speed_control.h"
#include "../Motor/wheel_feedback.h"
#include "../Nav/course.h"
#include "../Tracker/line_follower.h"
#include "../Tracker/line_sensor.h"
#include "ti_msp_dl_config.h"

#define CAMERA_FRAME_HEAD 0xAAU
#define CAMERA_CONFIRM_FRAMES 2U
#define CAMERA_MAX_FRAME_GAP_MS 2000U
#define CAMERA_TRACE_BYTES 16U
#define LED_TEST_STEP_MS 500U
#define TASK_HINT_HALF_PERIOD_MS 160U
#define LETTER_BLINK_HALF_PERIOD_MS 300U

typedef enum {APP_IDLE, APP_READING, APP_DRIVING} app_phase_t;
typedef enum {TASK_E = 1, TASK_RECOGNIZE = 2} app_task_t;
typedef enum {LED_IDLE, LED_SELF_TEST, LED_TASK_HINT, LED_ARRIVED, LED_LETTER} led_pattern_t;

static app_phase_t s_phase;
static app_task_t s_task = TASK_E;
static course_t s_course;
static uint32_t s_pressed_ms;
static uint32_t s_last_vision_ms;
static bool s_camera_expects_code;
static unsigned s_vision_count;
static char s_candidate;
static char s_letter;
static led_pattern_t s_led_pattern;
static uint32_t s_led_started_ms;
static struct camera_trace {
    uint32_t bytes;
    uint32_t overruns;
    uint32_t first_ms;
    uint8_t sample[CAMERA_TRACE_BYTES];
    unsigned used;
    bool truncated;
    bool overrun_pending;
    bool no_rx_reported;
} s_rx;

static const line_route_t s_following = {
    .target_distance_mm = 15000.0f,
    .cruise_speed_mm_s = 240.0f,
    .curve_speed_mm_s = 180.0f,
    .approach_speed_mm_s = 110.0f,
    .decel_distance_mm = 300.0f,
    .brake_lead_mm = 10.0f,
    .overrun_distance_mm = 50.0f,
    .line_loss_grace_ms = 220U,
    .finish_mode = LINE_FINISH_BY_DISTANCE,
};

static void UpdateLeds(uint32_t now_ms)
{
    uint32_t elapsed = now_ms - s_led_started_ms;
    bool red = false;
    bool green = false;

    switch (s_led_pattern) {
    case LED_SELF_TEST:
        /* The green step also indicates the default selection (Q1). */
        if (elapsed < LED_TEST_STEP_MS) {
            red = true;
        } else if (elapsed < 2U * LED_TEST_STEP_MS) {
            green = true;
        } else {
            s_led_pattern = LED_IDLE;
        }
        break;
    case LED_TASK_HINT: {
        uint32_t half_periods = elapsed / TASK_HINT_HALF_PERIOD_MS;
        if (half_periods >= 2U * (uint32_t)s_task) {
            s_led_pattern = LED_IDLE;
        } else {
            green = (half_periods % 2U) == 0U;
        }
        break;
    }
    case LED_ARRIVED:
        red = true;
        break;
    case LED_LETTER:
        if (s_letter == 'D') {
            red = green = (elapsed / LETTER_BLINK_HALF_PERIOD_MS) % 2U == 0U;
        } else {
            red = s_letter == 'A' || s_letter == 'C';
            green = s_letter == 'B' || s_letter == 'C';
        }
        break;
    default:
        break;
    }

    /* LaunchPad LED1 sinks current from 3V3. LED2 green sources current. */
    if (red) {
        DL_GPIO_clearPins(GPIO_LED1_PORT, GPIO_LED1_LED1_PIN);
    } else {
        DL_GPIO_setPins(GPIO_LED1_PORT, GPIO_LED1_LED1_PIN);
    }
    if (green) {
        DL_GPIO_setPins(GPIO_LED2_GREEN_PORT, GPIO_LED2_GREEN_LED2_GREEN_PIN);
    } else {
        DL_GPIO_clearPins(GPIO_LED2_GREEN_PORT, GPIO_LED2_GREEN_LED2_GREEN_PIN);
    }
}

static void ResetCameraInput(void)
{
    s_camera_expects_code = false;
    s_vision_count = 0U;
    DL_UART_clearInterruptStatus(UART_K230_INST, DL_UART_INTERRUPT_OVERRUN_ERROR);
    while (!DL_UART_isRXFIFOEmpty(UART_K230_INST)) {
        (void)DL_UART_receiveData(UART_K230_INST);
    }
}

/* Keep formatting out of the RX loop. Bound UART0 output even with noisy input. */
static void LogCameraInput(uint32_t now_ms)
{
    uint32_t elapsed = now_ms - s_pressed_ms;
    if (s_rx.overrun_pending) {
        UART_SendString_Debug("K230 RX OVERRUN\r\n");
        s_rx.overrun_pending = false;
    }
    if (s_rx.bytes == 0U && s_rx.overruns == 0U && !s_rx.no_rx_reported &&
        elapsed >= 1000U) {
        UART_SendString_Debug("K230 NO RX (PA25)\r\n");
        s_rx.no_rx_reported = true;
    }
    if (!s_rx.used) return;
    /* An AA arriving just before this tick usually has its code by the next. */
    if (s_rx.used == 1U && s_rx.sample[0] == CAMERA_FRAME_HEAD &&
        now_ms == s_rx.first_ms && elapsed < COURSE_RECOGNITION_MS) return;

    static const char hex[] = "0123456789ABCDEF";
    char data[3U * CAMERA_TRACE_BYTES];
    unsigned pos = 0U;
    for (unsigned i = 0U; i < s_rx.used; ++i) {
        uint8_t byte = s_rx.sample[i];
        if (i) data[pos++] = ' ';
        data[pos++] = hex[byte >> 4];
        data[pos++] = hex[byte & 0x0FU];
    }
    data[pos] = '\0';
    UART_Printf_Debug("K230 RX: %s%s\r\n", data, s_rx.truncated ? " ..." : "");
    s_rx.used = 0U;
    s_rx.truncated = false;
}

/* K230 sends 0xAA, followed by 0..3 (A..D) or 0xFF (no result). */
static void ReadCamera(uint32_t now_ms)
{
    if (DL_UART_getRawInterruptStatus(UART_K230_INST,
                                      DL_UART_INTERRUPT_OVERRUN_ERROR)) {
        if (s_phase == APP_READING) {
            ++s_rx.overruns;
            s_rx.overrun_pending = true;
        }
        ResetCameraInput();
        return;
    }
    while (!DL_UART_isRXFIFOEmpty(UART_K230_INST)) {
        uint8_t byte = DL_UART_receiveData(UART_K230_INST);
        if (s_phase != APP_READING) continue;
        ++s_rx.bytes;
        if (s_rx.used < CAMERA_TRACE_BYTES) {
            if (s_rx.used == 0U) s_rx.first_ms = now_ms;
            s_rx.sample[s_rx.used++] = byte;
        } else {
            s_rx.truncated = true;
        }
        if (s_vision_count >= CAMERA_CONFIRM_FRAMES) continue;
        if (byte == CAMERA_FRAME_HEAD) {
            s_camera_expects_code = true;
            continue;
        }
        if (!s_camera_expects_code) {
            continue;
        }
        s_camera_expects_code = false;
        if (byte > 3U) {
            s_vision_count = 0U;
            continue;
        }

        char letter = (char)('A' + byte);
        if (s_vision_count == 0U || letter != s_candidate ||
            now_ms - s_last_vision_ms > CAMERA_MAX_FRAME_GAP_MS) {
            s_candidate = letter;
            s_vision_count = 1U;
        } else {
            s_vision_count++;
        }
        s_last_vision_ms = now_ms;
    }
}

static void FinishRoute(bool success, const char *reason)
{
    WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);
    s_led_pattern = success ? LED_ARRIVED : LED_IDLE;
    s_phase = APP_IDLE;
    UART_SendString_Debug(reason);
}

static void StartRoute(char destination, uint32_t now_ms)
{
    if (LineSensor_GetDeviation() == LINE_SENSOR_DEVIATION_LOST ||
        !LineFollower_Start(&s_following, now_ms)) {
        FinishRoute(false, "START FAILED: line unavailable\r\n");
        return;
    }
    WheelFeedback_ResetOdometer();
    Course_Start(&s_course, destination, now_ms);
    s_course.start_ms = s_pressed_ms;
    s_phase = APP_DRIVING;
    UART_Printf_Debug("DRIVE %c\r\n", destination);
}

static void Drive(uint32_t now_ms)
{
    wheel_feedback_t wheels;
    WheelFeedback_Get(&wheels);
    course_input_t input = {
        .now_ms = now_ms,
        .left_mm = wheels.left.distance_mm,
        .right_mm = wheels.right.distance_mm,
        .line_healthy = LineSensor_IsCommunicationHealthy(),
        .wheels_moving = wheels.left.speed_mm_s > 5.0f ||
                         wheels.left.speed_mm_s < -5.0f ||
                         wheels.right.speed_mm_s > 5.0f ||
                         wheels.right.speed_mm_s < -5.0f,
    };

    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    input.frame = LineSensor_GetFrameCount();
    input.mask = LineSensor_GetMask();
    int16_t deviation = LineSensor_GetDeviation();
    __set_PRIMASK(irq_state);

    course_phase_t previous = s_course.phase;
    course_command_t command = Course_Update(&s_course, &input);
    static uint32_t last_logged_frame;
    if (input.frame != last_logged_frame && command.slow &&
        s_course.phase <= COURSE_APPROACH_BAR) {
        last_logged_frame = input.frame;
        UART_Printf_Debug("MARK t=%lu F=%lu O=%.0f M=%02X\r\n",
                          (unsigned long)now_ms, (unsigned long)input.frame,
                          wheels.vehicle_distance_mm, (unsigned)input.mask);
    }
    if (previous != s_course.phase) {
        UART_Printf_Debug("NAV %u>%u O=%.0f L=%.0f R=%.0f M=%02X\r\n",
                          (unsigned)previous, (unsigned)s_course.phase,
                          wheels.vehicle_distance_mm, input.left_mm, input.right_mm,
                          (unsigned)input.mask);
    }
    if (s_course.phase == COURSE_FAULT || s_course.phase == COURSE_DONE) {
        bool arrived = s_course.phase == COURSE_DONE;
        FinishRoute(arrived, arrived ? "ARRIVED\r\n" : "ROUTE FAILED\r\n");
        return;
    }

    if (command.action == COURSE_TRACK) {
        if (previous == COURSE_TURN_SETTLE && !LineFollower_Start(&s_following, now_ms)) {
            FinishRoute(false, "FOLLOWER RESTART FAILED\r\n");
            return;
        }
        line_follower_input_t follow = {
            .deviation = deviation,
            .line_valid = input.line_healthy && deviation != LINE_SENSOR_DEVIATION_LOST,
            .distance_mm = wheels.vehicle_distance_mm,
            .now_ms = now_ms,
        };
        line_follower_command_t target;
        if (LineFollower_Update20ms(&follow, &target) != LINE_FOLLOWER_RUNNING) {
            FinishRoute(false, "FOLLOWER FAILED\r\n");
            return;
        }
        float scale = command.slow ? 0.55f : 1.0f;
        command.left_mm_s = target.left_target_mm_s * scale;
        command.right_mm_s = target.right_target_mm_s * scale;
    } else if (command.action == COURSE_BRAKE) {
        WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);
        return;
    }

    WheelSpeedControl_SetTarget(command.left_mm_s, command.right_mm_s);
    WheelSpeedControl_Update20ms();
}

void AppMain_init(void)
{
    SYSCFG_DL_init();
    DL_GPIO_setPins(GPIO_LED1_PORT, GPIO_LED1_LED1_PIN);
    Motor_Init();
    Encoder_Init();
    WheelFeedback_Init();
    WheelSpeedControl_Init();
    WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);
    Button_Init();
    UART_Comm_Init();
    LineSensor_Init();
    LineFollower_Init();
    SystemTick_Init();
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_LINE_SENSOR_INST_INT_IRQN);
    __enable_irq();
    s_led_started_ms = SystemTick_GetMilliseconds();
    s_led_pattern = LED_SELF_TEST;
    UpdateLeds(s_led_started_ms);
    UART_SendString_Debug("LED TEST: RED -> GREEN (Q1)\r\n");
    UART_SendString_Debug("READY: S2 selects Q1/Q2 / S1 starts (Q1 default)\r\n");
}

void AppMain_run(void)
{
    uint32_t now_ms = SystemTick_GetMilliseconds();
    Button_Update(now_ms);
    ReadCamera(now_ms);
    if (!SystemTick_Take20ms()) return;

    LineSensor_Service(now_ms);
    WheelFeedback_Update20ms();
    uint32_t buttons = Button_TakeEvents();

    if (s_phase == APP_IDLE) {
        if (buttons == BUTTON_EVENT_S2_PRESSED) {
            s_task = s_task == TASK_E ? TASK_RECOGNIZE : TASK_E;
            s_led_started_ms = now_ms;
            s_led_pattern = LED_TASK_HINT;
            UART_Printf_Debug("SELECT Q%u\r\n", (unsigned int)s_task);
        } else if (buttons == BUTTON_EVENT_S1_PRESSED) {
            s_pressed_ms = now_ms;
            s_letter = 0;
            s_led_pattern = LED_IDLE;
            if (s_task == TASK_E) {
                StartRoute('E', now_ms);
            } else {
                WheelSpeedControl_Stop(MOTOR_STOP_BRAKE);
                ResetCameraInput();
                s_rx = (struct camera_trace){0};
                s_phase = APP_READING;
                UART_SendString_Debug("READING\r\n");
            }
        }
    } else if (s_phase == APP_READING) {
        LogCameraInput(now_ms);
        /* A pair may complete between the last two 20 ms ticks. */
        if (s_vision_count >= CAMERA_CONFIRM_FRAMES &&
            s_last_vision_ms - s_pressed_ms < COURSE_RECOGNITION_MS) {
            s_phase = APP_IDLE;
            s_letter = s_candidate;
            s_led_started_ms = now_ms;
            s_led_pattern = LED_LETTER;
            UART_Printf_Debug("LETTER %c\r\n", s_letter);
            UART_SendString_Debug("READ COMPLETE\r\n");
        } else if (now_ms - s_pressed_ms >= COURSE_RECOGNITION_MS) {
            s_phase = APP_IDLE;
            s_led_pattern = LED_IDLE;
            UART_Printf_Debug("K230 bytes=%lu overruns=%lu\r\n",
                              (unsigned long)s_rx.bytes, (unsigned long)s_rx.overruns);
            UART_SendString_Debug("CAMERA TIMEOUT\r\n");
        }
    }

    if (s_phase == APP_DRIVING) Drive(now_ms);
    UpdateLeds(now_ms);
}
#endif
