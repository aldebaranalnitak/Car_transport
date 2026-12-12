#ifndef DRIVE_CONFIG_H
#define DRIVE_CONFIG_H

/*
 * Vehicle-direction calibration.
 *
 * Keep +1 when the electrical/encoder direction matches the vehicle forward
 * direction. Change only the affected item to -1 after the suspended-wheel
 * direction test.
 */
#define MOTOR_LEFT_POLARITY       (-1)
#define MOTOR_RIGHT_POLARITY      (+1)
#define ENCODER_LEFT_POLARITY     (+1)
#define ENCODER_RIGHT_POLARITY    (-1)

/*
 * 编码器与车轮的运动学参数。
 *
 * 磁环有 13 对极，A 相使用双边沿计数；减速比为 20:1，故车轮转一圈
 * 会产生 13 * 2 * 20 = 520 个计数。轮径为 48 mm。
 */
#define ENCODER_POLE_PAIRS            (13U)
#define ENCODER_A_EDGE_MULTIPLIER     (2U)
#define GEAR_REDUCTION_RATIO          (20U)
#define WHEEL_COUNTS_PER_REV          \
    (ENCODER_POLE_PAIRS * ENCODER_A_EDGE_MULTIPLIER * GEAR_REDUCTION_RATIO)

#define WHEEL_DIAMETER_MM             (44.0f)
#define WHEEL_PI                      (3.14159265358979323846f)
#define WHEEL_MM_PER_COUNT            \
    ((WHEEL_PI * WHEEL_DIAMETER_MM) / (float)WHEEL_COUNTS_PER_REV)

/* 编码器反馈固定由 20 ms 系统节拍更新。 */
#define WHEEL_FEEDBACK_PERIOD_MS      (20U)
#define WHEEL_FEEDBACK_FILTER_SAMPLES (5U)

#if ((MOTOR_LEFT_POLARITY != 1) && (MOTOR_LEFT_POLARITY != -1))
#error "MOTOR_LEFT_POLARITY must be +1 or -1"
#endif

#if ((MOTOR_RIGHT_POLARITY != 1) && (MOTOR_RIGHT_POLARITY != -1))
#error "MOTOR_RIGHT_POLARITY must be +1 or -1"
#endif

#if ((ENCODER_LEFT_POLARITY != 1) && (ENCODER_LEFT_POLARITY != -1))
#error "ENCODER_LEFT_POLARITY must be +1 or -1"
#endif

#if ((ENCODER_RIGHT_POLARITY != 1) && (ENCODER_RIGHT_POLARITY != -1))
#error "ENCODER_RIGHT_POLARITY must be +1 or -1"
#endif

#endif /* DRIVE_CONFIG_H */
