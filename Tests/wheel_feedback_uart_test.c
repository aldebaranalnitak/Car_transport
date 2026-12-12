#include "wheel_feedback_uart_test.h"

#include "../Comm/uart_comm.h"
#include "../Core/system_tick.h"
#include "../Motor/encoder.h"
#include "../Motor/wheel_feedback.h"
#include "ti_msp_dl_config.h"

void WheelFeedbackUartTest_init(void)
{
    SYSCFG_DL_init();

    /* 先建立底层计数，再以当前值作为速度和里程的零点。 */
    Encoder_Init();
    WheelFeedback_Init();
    UART_Comm_Init();
    SystemTick_Init();

    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    __enable_irq();

    UART_SendString_Debug("Wheel feedback UART test\r\n");
    UART_SendString_Debug("Output: left/right speed, wheel distance, vehicle distance.\r\n");
}

void WheelFeedbackUartTest_run(void)
{
    if (SystemTick_Take20ms()) {
        /* 与正式控制一致：每个 20 ms 节拍只更新一次反馈。 */
        WheelFeedback_Update20ms();
    }

    if (SystemTick_Take100ms()) {
        wheel_feedback_t feedback;

        WheelFeedback_Get(&feedback);
        UART_Printf_Debug("L v=%7.1f d=%8.1f | R v=%7.1f d=%8.1f | car=%8.1f mm\r\n",
                          feedback.left.speed_mm_s,
                          feedback.left.distance_mm,
                          feedback.right.speed_mm_s,
                          feedback.right.distance_mm,
                          feedback.vehicle_distance_mm);
    }
}
