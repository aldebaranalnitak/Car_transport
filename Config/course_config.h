#ifndef COURSE_CONFIG_H
#define COURSE_CONFIG_H

/* 初值取自修复版地图的比例估算。须用正式布置的赛道和底盘标定。 */
#define COURSE_T_MIN_MM          3650.0f
#define COURSE_T_MAX_MM          4350.0f
#define COURSE_FORK_MIN_MM        150.0f
#define COURSE_FORK_MAX_MM        360.0f
#define COURSE_BAR_MIN_MM          30.0f
#define COURSE_BAR_MAX_MM         220.0f
#define COURSE_SENSOR_LEAD_MM     190.0f
#define COURSE_FORK_ADVANCE_MM    120.0f
#define COURSE_FORK_RADIUS_MM     120.0f
#define COURSE_ARC_SPEED          135.0f
#define COURSE_E_BRAKE_MM         420.0f
#define COURSE_TARGET_BRAKE_MM    230.0f
#define COURSE_TRACK_WIDTH_MM     120.0f
#define COURSE_STRAIGHT_SPEED     110.0f
#define COURSE_PIVOT_SPEED         85.0f
#define COURSE_TURN_BRAKE_LEAD_RAD  0.12f
#define COURSE_TURN_SETTLE_MS       160U
#define COURSE_TURN_REACQUIRE_MS   1100U
#define COURSE_STOP_SETTLE_MS       400U
#define COURSE_STAGE_TIMEOUT_MS    6000U
#define COURSE_RECOGNITION_MS     15000U
#define COURSE_DETECT_FRAMES          2U

#endif


