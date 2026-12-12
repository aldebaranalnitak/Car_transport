#include "line_sensor_uart_test.h"

#include "../Comm/uart_comm.h"
#include "../Core/system_tick.h"
#include "../Tracker/line_sensor.h"
#include "ti_msp_dl_config.h"

static void LineSensorUartTest_PrintStatus(void)
{
    uint8_t mask = LineSensor_GetMask();
    uint32_t frame_count = LineSensor_GetFrameCount();
    uint32_t now_ms = SystemTick_GetMilliseconds();
    int16_t deviation = LineSensor_GetDeviation();

    UART_Printf_Debug(
        "t=%6lu link=%s frames=%lu detect=0x%02X "
        "X1..X8=%u%u%u%u%u%u%u%u ",
        (unsigned long)now_ms,
        LineSensor_IsCommunicationHealthy() ? "OK" : "LOST",
        (unsigned long)frame_count,
        (unsigned int)mask,
        (mask >> 0U) & 1U,
        (mask >> 1U) & 1U,
        (mask >> 2U) & 1U,
        (mask >> 3U) & 1U,
        (mask >> 4U) & 1U,
        (mask >> 5U) & 1U,
        (mask >> 6U) & 1U,
        (mask >> 7U) & 1U);

    if (deviation == LINE_SENSOR_DEVIATION_LOST) {
        UART_SendString_Debug("dev=LOST\r\n");
    } else {
        UART_Printf_Debug("dev=%d\r\n", deviation);
    }
}

void LineSensorUartTest_init(void)
{
    SYSCFG_DL_init();
    UART_Comm_Init();
    SystemTick_Init();
    LineSensor_Init();

    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_LINE_SENSOR_INST_INT_IRQN);
    __enable_irq();

    UART_SendString_Debug("\r\nLine sensor UART link test 25\r\n");
    UART_SendString_Debug("UART1 module <-> parser <-> UART0 serial output\r\n");
    UART_SendString_Debug("Detect bit: 1=line detected; dev range -7..+7\r\n");
}

void LineSensorUartTest_run(void)
{
    if (SystemTick_Take20ms()) {
        LineSensor_Service(SystemTick_GetMilliseconds());
    }

    if (SystemTick_Take100ms()) {
        LineSensorUartTest_PrintStatus();
    }
}
