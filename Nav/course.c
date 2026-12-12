#include "course.h"

static float Abs(float value)
{
    return value < 0.0f ? -value : value;
}

static float Clamp(float value, float limit)
{
    if (value < -limit) return -limit;
    if (value > limit) return limit;
    return value;
}

static unsigned BlackCount(uint8_t mask)
{
    unsigned count = 0;
    for (; mask != 0; mask >>= 1) {
        count += (mask & 1U);
    }
    return count;
}

static void Enter(course_t *course, course_phase_t phase,
                  const course_input_t *in)
{
    course->phase = phase;
    course->phase_ms = in->now_ms;
    course->left_start = in->left_mm;
    course->right_start = in->right_mm;
    course->last_frame = in->frame;
    course->matching_frames = 0;
}

static bool Confirm(course_t *course, uint32_t sequence, bool match)
{
    if (!match) course->matching_frames = 0;
    if (course->last_frame != sequence) {
        course->last_frame = sequence;
        if (match) if (course->matching_frames < COURSE_DETECT_FRAMES) course->matching_frames++;
    }
    return course->matching_frames >= COURSE_DETECT_FRAMES;
}

int Course_TurnDirection(char destination, bool at_destination_fork)
{
    if (destination < 'A' || destination > 'D') return 0;
    if (at_destination_fork) return (destination == 'A' || destination == 'C') ? -1 : 1;
    return destination <= 'B' ? 1 : -1;
}

void Course_Start(course_t *course, char destination, uint32_t now_ms)
{
    *course = (course_t){0};
    course->phase = COURSE_APPROACH_T;
    course->destination = destination;
    course->start_ms = now_ms;
}

course_command_t Course_Update(course_t *course, const course_input_t *in)
{
    const course_command_t brake = {COURSE_BRAKE, 0.0f, 0.0f, true};
    float left = in->left_mm - course->left_start;
    float right = in->right_mm - course->right_start;
    float distance = (left + right) * 0.5f;
    float correction = Clamp((right - left) * 2.0f, 35.0f);
    course_command_t straight = {COURSE_STRAIGHT,
        COURSE_STRAIGHT_SPEED + correction, COURSE_STRAIGHT_SPEED - correction, true};
    course_command_t track = {COURSE_TRACK, 0.0f, 0.0f, false};
    uint32_t elapsed = in->now_ms - course->phase_ms;
    uint32_t deadline = course->destination == 'E' ? 45000U : 60000U;

    if (course->phase == COURSE_DONE || course->phase == COURSE_FAULT) return brake;

    if (in->now_ms - course->start_ms >= deadline) {
        Enter(course, COURSE_FAULT, in);
        return brake;
    }

    if (course->phase <= COURSE_APPROACH_BAR) {
        float minimum = COURSE_T_MIN_MM;
        float maximum = COURSE_T_MAX_MM;
        unsigned black = BlackCount(in->mask);
        bool wide = black >= 5U && (in->mask & 0x03U) && (in->mask & 0xc0U);
        bool matches = wide;

        if (course->phase == COURSE_APPROACH_FORK) {
            minimum = COURSE_FORK_MIN_MM;
            maximum = COURSE_FORK_MAX_MM;
            matches = black >= 4U && (in->mask & 0x07U) && (in->mask & 0xe0U);
        } else if (course->phase == COURSE_APPROACH_BAR) {
            minimum = COURSE_BAR_MIN_MM;
            maximum = COURSE_BAR_MAX_MM;
        }

        if (distance > maximum) {
            Enter(course, COURSE_FAULT, in);
            return brake;
        }
        track.slow = distance >= minimum - 150.0f;
        if (distance < minimum || !in->line_healthy || !matches) {
            course->matching_frames = 0U;
            return track;
        }

        straight.left_mm_s = COURSE_STRAIGHT_SPEED;
        straight.right_mm_s = COURSE_STRAIGHT_SPEED;
        if (!Confirm(course, in->frame, true)) return straight;

        if (course->phase == COURSE_APPROACH_BAR || course->destination == 'E') {
            Enter(course, COURSE_PARK, in);
        } else {
            bool second = course->phase == COURSE_APPROACH_FORK;
            course->next = second ? COURSE_APPROACH_BAR : COURSE_APPROACH_FORK;
            course->turn_rad = (second ? 1.0472f : 1.5708f) *
                (float)Course_TurnDirection(course->destination, second);
            Enter(course, COURSE_ALIGN_AXLE, in);
        }
        return straight;
    }

    if (elapsed >= COURSE_STAGE_TIMEOUT_MS) {
        Enter(course, COURSE_FAULT, in);
        return brake;
    }

    switch (course->phase) {
    case COURSE_ALIGN_AXLE: {
        float advance = course->next == COURSE_APPROACH_BAR ?
                        COURSE_FORK_ADVANCE_MM : COURSE_SENSOR_LEAD_MM;
        if (distance < advance) return straight;
        Enter(course, COURSE_TURN, in);
        if (course->next == COURSE_APPROACH_BAR) return straight;
        return brake;
    }

    case COURSE_TURN: {
        float direction = course->turn_rad > 0.0f ? 1.0f : -1.0f;
        float turned = direction * (right - left) / COURSE_TRACK_WIDTH_MM;
        if (turned >= Abs(course->turn_rad) - COURSE_TURN_BRAKE_LEAD_RAD) {
            Enter(course, COURSE_TURN_SETTLE, in);
            return brake;
        }
        /* 在第二个 Y 形口提前切入圆弧，为分叉中央的红色内角留出空间。 */
        if (course->next == COURSE_APPROACH_BAR) {
            float difference = direction * COURSE_ARC_SPEED * COURSE_TRACK_WIDTH_MM /
                               (2.0f * COURSE_FORK_RADIUS_MM);
            course_command_t arc = {COURSE_ROTATE, COURSE_ARC_SPEED - difference,
                                    COURSE_ARC_SPEED + difference, true};
            return arc;
        }
        float turn_speed = direction * COURSE_PIVOT_SPEED;
        course_command_t turn = {COURSE_ROTATE, -turn_speed, turn_speed, true};
        return turn;
    }

    case COURSE_TURN_SETTLE: {
        if (elapsed >= COURSE_TURN_REACQUIRE_MS) {
            Enter(course, COURSE_FAULT, in);
            return brake;
        }
        bool centered = in->line_healthy && (in->mask & 0x18U) &&
                        BlackCount(in->mask) <= 3U;
        if (Confirm(course, in->frame, centered &&
                    elapsed >= COURSE_TURN_SETTLE_MS && !in->wheels_moving)) {
            Enter(course, course->next, in);
            track.slow = true;
            return track;
        }
        return brake;
    }

    case COURSE_PARK:
        if (distance < (course->destination == 'E' ? COURSE_E_BRAKE_MM :
                        COURSE_TARGET_BRAKE_MM)) return straight;
        Enter(course, COURSE_STOPPING, in);
        return brake;

    case COURSE_STOPPING:
        if (elapsed >= COURSE_STOP_SETTLE_MS && !in->wheels_moving) {
            Enter(course, COURSE_DONE, in);
        }
        return brake;

    default:
        Enter(course, COURSE_FAULT, in);
        return brake;
    }
}



