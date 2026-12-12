#ifndef WHEEL_FEEDBACK_UART_TEST_H
#define WHEEL_FEEDBACK_UART_TEST_H

/* 轮速与里程 UART 测试，使用 BOARD_IO_TEST_MODE == 23 选择。 */
void WheelFeedbackUartTest_init(void);
void WheelFeedbackUartTest_run(void);

#endif /* WHEEL_FEEDBACK_UART_TEST_H */
