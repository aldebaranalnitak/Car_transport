#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    LINE_FINISH_BY_DISTANCE = 0,
    LINE_FINISH_BY_MARKER,
} line_finish_mode_t;

typedef enum {
    LINE_FOLLOWER_IDLE = 0,
    LINE_FOLLOWER_RUNNING,
    LINE_FOLLOWER_ARRIVED,
    LINE_FOLLOWER_FAULT_LINE,
    LINE_FOLLOWER_FAULT_ROUTE,
} line_follower_state_t;

typedef struct {
    float target_distance_mm;
    float cruise_speed_mm_s;
    float curve_speed_mm_s;
    float approach_speed_mm_s;
    float decel_distance_mm;
    float brake_lead_mm;
    float marker_arm_distance_mm;
    float overrun_distance_mm;
    uint32_t line_loss_grace_ms;
    uint32_t route_timeout_ms; /* 0 disables the route timeout. */
    uint8_t marker_confirm_samples;
    line_finish_mode_t finish_mode;
} line_route_t;

typedef struct {
    float deviation_filter_alpha;
    float center_deadband;
    float steer_kp_linear;
    float steer_kp_quadratic;
    float steer_kd;
    float steering_limit_mm_s;
    float steering_step_mm_s;
    float curve_filter_alpha;
    float curve_full_deviation;
    float target_limit_mm_s;
    float lost_speed_mm_s;
} line_follower_tuning_t;

typedef struct {
    int16_t deviation;
    bool line_valid;
    bool finish_marker_detected;
    float distance_mm;
    uint32_t now_ms;
} line_follower_input_t;

typedef struct {
    float left_target_mm_s;
    float right_target_mm_s;
} line_follower_command_t;

typedef struct {
    line_follower_state_t state;
    int16_t deviation;
    float filtered_deviation;
    float curve_level;
    float base_speed_mm_s;
    float steering_mm_s;
    float left_target_mm_s;
    float right_target_mm_s;
    float distance_mm;
    float remaining_mm;
    uint32_t elapsed_ms;
    uint32_t line_loss_ms;
    bool finish_marker_armed;
} line_follower_status_t;

void LineFollower_Init(void);

/* Validate and apply tuning. Safe to call from the cooperative main loop. */
bool LineFollower_SetTuning(const line_follower_tuning_t *tuning);

void LineFollower_GetTuning(line_follower_tuning_t *tuning);

bool LineFollower_Start(const line_route_t *route, uint32_t now_ms);

line_follower_state_t LineFollower_Update20ms(
    const line_follower_input_t *input,
    line_follower_command_t *command);

void LineFollower_Reset(void);

void LineFollower_GetStatus(line_follower_status_t *status);

#endif /* LINE_FOLLOWER_H */
