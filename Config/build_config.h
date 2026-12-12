#ifndef BUILD_CONFIG_H
#define BUILD_CONFIG_H

/*
 * Test modes: 21 motor S2, 22 encoder count UART,
 * 23 wheel feedback UART, 24 wheel speed PID UART,
 * 25 line-sensor UART, 26 continuous line following,
 * 27 A-point single-lap line following.
 */
#ifndef BOARD_IO_TEST_MODE
#define BOARD_IO_TEST_MODE (0)
#endif

/* 仅供 BOARD_IO_TEST_MODE == 21 的悬空轮方向测试使用。 */
#ifndef MOTOR_S2_TEST_PWM
#define MOTOR_S2_TEST_PWM (1200)
#endif

#endif

