#include "encoder_uart_test.h"

#include "../Comm/uart_comm.h"
#include "../Motor/encoder.h"
#include "ti_msp_dl_config.h"

/* CPU is configured at 80 MHz: output one sample every 100 ms. */
#define ENCODER_UART_TEST_PERIOD_CYCLES (8000000U)

void EncoderUartTest_init(void)
{
    SYSCFG_DL_init();

    Encoder_Init();
    UART_Comm_Init();
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    __enable_irq();

    UART_SendString_Debug("Encoder UART test\r\n");
    UART_SendString_Debug("Move a wheel forward: its count must increase.\r\n");
}

void EncoderUartTest_run(void)
{
    encoder_counts_t counts;

    Encoder_Read(&counts);
    UART_Printf_Debug("Left: %ld  Right: %ld\r\n",
                      (long)counts.left, (long)counts.right);

    delay_cycles(ENCODER_UART_TEST_PERIOD_CYCLES);
}
