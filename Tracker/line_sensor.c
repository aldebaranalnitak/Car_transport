/**
 * @file line_sensor.c
 * @brief UART frame receiver and line-deviation estimator for YB-MUX04-2.0.
 */

#include "line_sensor.h"

#include "ti_msp_dl_config.h"

#define LINE_SENSOR_START_COMMAND             "$0,0,1#"
#define LINE_SENSOR_RETRY_INTERVAL_MS         (100U)
#define LINE_SENSOR_FRAME_TIMEOUT_MS          (300U)
#define LINE_SENSOR_MAX_START_RETRIES         (3U)

typedef enum {
    PARSE_WAIT_START = 0,
    PARSE_WAIT_TYPE,
    PARSE_WAIT_HEADER_COMMA,
    PARSE_WAIT_FIELD_X,
    PARSE_WAIT_FIELD_INDEX,
    PARSE_WAIT_FIELD_COLON,
    PARSE_WAIT_FIELD_VALUE,
    PARSE_WAIT_FIELD_COMMA,
    PARSE_WAIT_END
} line_sensor_parse_state_t;

/* Updated only by the UART interrupt after a complete, validated frame. */
static volatile uint8_t s_line_mask;
static volatile uint32_t s_frame_sequence;

static line_sensor_parse_state_t s_parse_state;
static uint8_t s_field_index;
static uint8_t s_candidate_mask;

/* Communication supervision is owned by the cooperative caller. */
static uint32_t s_observed_sequence;
static uint32_t s_last_frame_ms;
static uint32_t s_last_command_ms;
static uint8_t s_retry_count;
static bool s_communication_healthy;

static void LineSensor_ParseByte(uint8_t byte);
static void LineSensor_ResetParser(void);
static void LineSensor_SendStartCommand(void);
static uint32_t LineSensor_ReadFrameSequence(void);
static bool LineSensor_Elapsed(uint32_t now_ms, uint32_t then_ms,
                               uint32_t interval_ms);

void UART1_IRQHandler(void)
{
    uint32_t status = DL_UART_getEnabledInterruptStatus(
        UART_LINE_SENSOR_INST, DL_UART_INTERRUPT_OVERRUN_ERROR);

    if ((status & DL_UART_INTERRUPT_OVERRUN_ERROR) != 0U) {
        LineSensor_ResetParser();
        DL_UART_clearInterruptStatus(
            UART_LINE_SENSOR_INST, DL_UART_INTERRUPT_OVERRUN_ERROR);
    }

    while (!DL_UART_isRXFIFOEmpty(UART_LINE_SENSOR_INST)) {
        LineSensor_ParseByte(DL_UART_receiveData(UART_LINE_SENSOR_INST));
    }
}

void LineSensor_Init(void)
{
    s_line_mask = 0U;
    s_frame_sequence = 0U;
    LineSensor_ResetParser();

    s_observed_sequence = 0U;
    s_last_frame_ms = 0U;
    s_last_command_ms = 0U;
    s_retry_count = 0U;
    s_communication_healthy = false;

    LineSensor_SendStartCommand();
}

void LineSensor_Service(uint32_t now_ms)
{
    uint32_t frame_sequence = LineSensor_ReadFrameSequence();

    if (frame_sequence != s_observed_sequence) {
        s_observed_sequence = frame_sequence;
        s_last_frame_ms = now_ms;
        s_retry_count = 0U;
        s_communication_healthy = true;
    } else if (s_communication_healthy &&
               LineSensor_Elapsed(now_ms, s_last_frame_ms,
                                  LINE_SENSOR_FRAME_TIMEOUT_MS)) {
        s_communication_healthy = false;
    }

    if (!s_communication_healthy &&
        (s_retry_count < LINE_SENSOR_MAX_START_RETRIES) &&
        LineSensor_Elapsed(now_ms, s_last_command_ms,
                           LINE_SENSOR_RETRY_INTERVAL_MS)) {
        LineSensor_SendStartCommand();
        s_last_command_ms = now_ms;
        s_retry_count++;
    }
}

int16_t LineSensor_GetDeviation(void)
{
    static const int8_t weights[8] = { -7, -5, -3, -1, 1, 3, 5, 7 };
    uint8_t line_mask;
    int16_t sum = 0;
    uint8_t count = 0U;
    uint8_t index;

    if (!s_communication_healthy) {
        return LINE_SENSOR_DEVIATION_LOST;
    }

    line_mask = s_line_mask;
    for (index = 0U; index < 8U; index++) {
        if ((line_mask & (uint8_t)(1U << index)) != 0U) {
            sum += weights[index];
            count++;
        }
    }

    return (count == 0U) ? LINE_SENSOR_DEVIATION_LOST : (int16_t)(sum / count);
}

bool LineSensor_IsCommunicationHealthy(void)
{
    return s_communication_healthy;
}

uint8_t LineSensor_GetMask(void)
{
    return s_line_mask;
}

uint8_t LineSensor_GetActiveCount(void)
{
    uint8_t mask = s_line_mask;
    uint8_t count = 0U;

    while (mask != 0U) {
        count = (uint8_t)(count + (mask & 1U));
        mask >>= 1U;
    }
    return count;
}

uint32_t LineSensor_GetFrameCount(void)
{
    return LineSensor_ReadFrameSequence();
}

static void LineSensor_ParseByte(uint8_t byte)
{
    switch (s_parse_state) {
    case PARSE_WAIT_START:
        if (byte == '$') {
            s_parse_state = PARSE_WAIT_TYPE;
        }
        break;

    case PARSE_WAIT_TYPE:
        if (byte == 'D') {
            s_parse_state = PARSE_WAIT_HEADER_COMMA;
        } else {
            LineSensor_ResetParser();
            if (byte == '$') {
                s_parse_state = PARSE_WAIT_TYPE;
            }
        }
        break;

    case PARSE_WAIT_HEADER_COMMA:
        if (byte == ',') {
            s_field_index = 0U;
            s_candidate_mask = 0U;
            s_parse_state = PARSE_WAIT_FIELD_X;
        } else {
            LineSensor_ResetParser();
        }
        break;

    case PARSE_WAIT_FIELD_X:
        if (byte == 'x') {
            s_parse_state = PARSE_WAIT_FIELD_INDEX;
        } else {
            LineSensor_ResetParser();
        }
        break;

    case PARSE_WAIT_FIELD_INDEX:
        if (byte == (uint8_t)('1' + s_field_index)) {
            s_parse_state = PARSE_WAIT_FIELD_COLON;
        } else {
            LineSensor_ResetParser();
        }
        break;

    case PARSE_WAIT_FIELD_COLON:
        if (byte == ':') {
            s_parse_state = PARSE_WAIT_FIELD_VALUE;
        } else {
            LineSensor_ResetParser();
        }
        break;

    case PARSE_WAIT_FIELD_VALUE:
        if (byte == '0') {
            s_candidate_mask |= (uint8_t)(1U << s_field_index);
        } else if (byte != '1') {
            LineSensor_ResetParser();
            break;
        }

        s_parse_state = (s_field_index == 7U) ? PARSE_WAIT_END
                                               : PARSE_WAIT_FIELD_COMMA;
        break;

    case PARSE_WAIT_FIELD_COMMA:
        if (byte == ',') {
            s_field_index++;
            s_parse_state = PARSE_WAIT_FIELD_X;
        } else {
            LineSensor_ResetParser();
        }
        break;

    case PARSE_WAIT_END:
        if (byte == '#') {
            s_line_mask = s_candidate_mask;
            s_frame_sequence++;
        }
        LineSensor_ResetParser();
        break;

    default:
        LineSensor_ResetParser();
        break;
    }
}

static void LineSensor_ResetParser(void)
{
    s_parse_state = PARSE_WAIT_START;
    s_field_index = 0U;
    s_candidate_mask = 0U;
}

static void LineSensor_SendStartCommand(void)
{
    const char *command = LINE_SENSOR_START_COMMAND;

    while (*command != '\0') {
        while (DL_UART_isTXFIFOFull(UART_LINE_SENSOR_INST)) {
        }
        DL_UART_transmitData(UART_LINE_SENSOR_INST, (uint8_t)*command);
        command++;
    }
}

static uint32_t LineSensor_ReadFrameSequence(void)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t frame_sequence;

    __disable_irq();
    frame_sequence = s_frame_sequence;
    __set_PRIMASK(primask);
    return frame_sequence;
}

static bool LineSensor_Elapsed(uint32_t now_ms, uint32_t then_ms,
                               uint32_t interval_ms)
{
    return ((uint32_t)(now_ms - then_ms) >= interval_ms);
}
