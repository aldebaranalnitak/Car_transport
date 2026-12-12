#ifndef WHEEL_SPEED_CONTROL_UART_TEST_H
#define WHEEL_SPEED_CONTROL_UART_TEST_H

/* 左右轮速闭环测试，使用 BOARD_IO_TEST_MODE == 24 选择。 */
void WheelSpeedControlUartTest_init(void);
void WheelSpeedControlUartTest_run(void);

#endif /* WHEEL_SPEED_CONTROL_UART_TEST_H */
