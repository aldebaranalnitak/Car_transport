#include "Config/build_config.h"

#if BOARD_IO_TEST_MODE == 21
#include "Tests/motor_s2_test.h"
#elif BOARD_IO_TEST_MODE == 22
#include "Tests/encoder_uart_test.h"
#elif BOARD_IO_TEST_MODE == 23
#include "Tests/wheel_feedback_uart_test.h"
#elif BOARD_IO_TEST_MODE == 24
#include "Tests/wheel_speed_control_uart_test.h"
#elif BOARD_IO_TEST_MODE == 25
#include "Tests/line_sensor_uart_test.h"
#elif BOARD_IO_TEST_MODE == 26
#include "Tests/line_follower_route_test.h"
#elif BOARD_IO_TEST_MODE == 27
#include "Tests/line_follower_lap_test.h"
#else
#include "app_main.h"
#endif

int main(void)
{
#if BOARD_IO_TEST_MODE == 21
    MotorS2Test_init();
#elif BOARD_IO_TEST_MODE == 22
    EncoderUartTest_init();
#elif BOARD_IO_TEST_MODE == 23
    WheelFeedbackUartTest_init();
#elif BOARD_IO_TEST_MODE == 24
    WheelSpeedControlUartTest_init();
#elif BOARD_IO_TEST_MODE == 25
    LineSensorUartTest_init();
#elif BOARD_IO_TEST_MODE == 26
    LineFollowerRouteTest_init();
#elif BOARD_IO_TEST_MODE == 27
    LineFollowerLapTest_init();
#else
    AppMain_init();
#endif

    while (1) {
#if BOARD_IO_TEST_MODE == 21
        MotorS2Test_run();
#elif BOARD_IO_TEST_MODE == 22
        EncoderUartTest_run();
#elif BOARD_IO_TEST_MODE == 23
        WheelFeedbackUartTest_run();
#elif BOARD_IO_TEST_MODE == 24
        WheelSpeedControlUartTest_run();
#elif BOARD_IO_TEST_MODE == 25
        LineSensorUartTest_run();
#elif BOARD_IO_TEST_MODE == 26
        LineFollowerRouteTest_run();
#elif BOARD_IO_TEST_MODE == 27
        LineFollowerLapTest_run();
#else
        AppMain_run();
#endif
    }
}
