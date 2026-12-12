#ifndef COURSE_H
#define COURSE_H

#include <stdbool.h>
#include <stdint.h>
#include "../Config/course_config.h"

typedef enum {
    COURSE_APPROACH_T, COURSE_APPROACH_FORK, COURSE_APPROACH_BAR,
    COURSE_ALIGN_AXLE, COURSE_TURN, COURSE_TURN_SETTLE, COURSE_PARK, COURSE_STOPPING,
    COURSE_DONE, COURSE_FAULT
} course_phase_t;

typedef enum {
    COURSE_TRACK, COURSE_STRAIGHT, COURSE_ROTATE, COURSE_BRAKE
} course_action_t;

typedef struct {
    float left_mm, right_mm;
    uint32_t now_ms, frame;
    uint8_t mask;
    bool line_healthy, wheels_moving;
} course_input_t;

typedef struct {
    course_action_t action;
    float left_mm_s, right_mm_s;
    bool slow;
} course_command_t;

typedef struct {
    course_phase_t phase, next;
    char destination;
    uint32_t start_ms, phase_ms, last_frame;
    float left_start, right_start, turn_rad;
    uint8_t matching_frames;
} course_t;

/* Positive is left in vehicle coordinates. */
int Course_TurnDirection(char destination, bool at_destination_fork);
void Course_Start(course_t *course, char destination, uint32_t now_ms);
course_command_t Course_Update(course_t *course, const course_input_t *in);

#endif

