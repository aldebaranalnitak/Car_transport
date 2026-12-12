#ifndef MOTOR_S2_TEST_H
#define MOTOR_S2_TEST_H

/*
 * Motor direction check, selected with BOARD_IO_TEST_MODE == 21.
 * The wheels coast at startup. Hold S2 to command both wheels forward.
 */
void MotorS2Test_init(void);
void MotorS2Test_run(void);

#endif /* MOTOR_S2_TEST_H */
