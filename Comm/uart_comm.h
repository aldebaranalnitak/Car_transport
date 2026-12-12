/**
 * ============================================================
 *  uart_comm.h - 串口通信模块
 *  硬件: MSPM0G3507
 *
 *  UART0 调试输出:
 *    PA10=TX, 115200-8N1, 仅发送
 *    软件发送队列(512字节) + TX FIFO中断，队列满时丢弃新日志
 * ============================================================
 */

#ifndef __UART_COMM_H__
#define __UART_COMM_H__

#include <stdint.h>
#include <stdbool.h>

/* ============================================================
 *  函数声明
 * ============================================================ */

/** @brief 初始化UART0异步调试发送 */
void UART_Comm_Init(void);

/** @brief 将字节加入UART0调试发送队列 */
void UART_SendByte_Debug(uint8_t data);

/** @brief 将字符串加入UART0调试发送队列 */
void UART_SendString_Debug(const char *str);

/** @brief 调试格式化输出 (基于sprintf) */
void UART_Printf_Debug(const char *fmt, ...);

/** @brief 获取因调试发送队列已满而丢弃的字节数 */
uint32_t UART_GetDroppedBytes_Debug(void);

#endif /* __UART_COMM_H__ */
