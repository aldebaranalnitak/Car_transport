/**
 * ============================================================
 *  uart_comm.c - 串口通信模块实现
 *  硬件: MSPM0G3507
 *
 *  UART0 调试输出:
 *    PA10=TX, 115200-8N1, 仅发送
 *    软件发送队列(512字节) + TX FIFO中断，队列满时丢弃新日志
 * ============================================================
 */

#include "uart_comm.h"
#include "ti_msp_dl_config.h"
#include <stdarg.h>
#include <stdio.h>

#define DEBUG_UART_TX_BUFFER_SIZE  (512U)
#define DEBUG_UART_TX_BUFFER_MASK  (DEBUG_UART_TX_BUFFER_SIZE - 1U)

static uint8_t g_tx_buffer[DEBUG_UART_TX_BUFFER_SIZE];
static volatile uint16_t g_tx_head = 0;
static volatile uint16_t g_tx_tail = 0;
static volatile uint32_t g_tx_dropped_bytes = 0;

static bool debug_tx_enqueue(uint8_t data)
{
    uint16_t next_head =
        (uint16_t)((g_tx_head + 1U) & DEBUG_UART_TX_BUFFER_MASK);

    if (next_head == g_tx_tail) {
        g_tx_dropped_bytes++;
        return false;
    }

    g_tx_buffer[g_tx_head] = data;
    g_tx_head = next_head;
    return true;
}

/* ============================================================
 *  串口初始化
 * ============================================================ */
void UART_Comm_Init(void)
{
    g_tx_head = 0;
    g_tx_tail = 0;
    g_tx_dropped_bytes = 0;
    DL_UART_disableInterrupt(UART_0_INST, DL_UART_INTERRUPT_TX);
}

/* ============================================================
 *  UART0调试输出（到电脑串口助手）- 异步队列方式
 * ============================================================ */
void UART_SendByte_Debug(uint8_t data)
{
    if (debug_tx_enqueue(data)) {
        DL_UART_enableInterrupt(UART_0_INST, DL_UART_INTERRUPT_TX);
    }
}

void UART_SendString_Debug(const char *str)
{
    if (str == NULL) return;
    while (*str)
    {
        UART_SendByte_Debug((uint8_t)(*str));
        str++;
    }
}

/* ============================================================
 *  调试格式化输出
 * ============================================================ */
void UART_Printf_Debug(const char *fmt, ...)
{
    char buf[128];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    UART_SendString_Debug(buf);
}

uint32_t UART_GetDroppedBytes_Debug(void)
{
    return g_tx_dropped_bytes;
}

void UART0_IRQHandler(void)
{
    while (!DL_UART_isTXFIFOFull(UART_0_INST) && (g_tx_tail != g_tx_head))
    {
        DL_UART_transmitData(UART_0_INST, g_tx_buffer[g_tx_tail]);
        g_tx_tail = (uint16_t)((g_tx_tail + 1U) & DEBUG_UART_TX_BUFFER_MASK);
    }

    if (g_tx_tail == g_tx_head) {
        DL_UART_disableInterrupt(UART_0_INST, DL_UART_INTERRUPT_TX);
    }
}
