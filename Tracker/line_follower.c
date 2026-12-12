#include "line_follower.h"

#define LINE_FOLLOWER_PERIOD_S              (0.020f)

static const line_follower_tuning_t s_default_tuning = {
    .deviation_filter_alpha = 0.30f,
    .center_deadband = 0.50f,
    .steer_kp_linear = 10.0f,
    .steer_kp_quadratic = 2.5f,
    .steer_kd = 0.0f,
    .steering_limit_mm_s = 150.0f,
    .steering_step_mm_s = 25.0f,
    .curve_filter_alpha = 0.15f,
    .curve_full_deviation = 3.0f,
    .target_limit_mm_s = 450.0f,
    .lost_speed_mm_s = 100.0f,
};

static line_route_t s_route;
static line_follower_tuning_t s_tuning;
static line_follower_status_t s_status;
static uint32_t s_start_ms;
static uint32_t s_last_valid_line_ms;
static uint8_t s_marker_confirm_count;
static bool s_has_valid_line;
static bool s_marker_departed;
static float s_filtered_deviation;
static float s_curve_level;
static float s_steering_command;
static float s_previous_error;
static bool s_has_previous_error;

static float LineFollower_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static float LineFollower_Min(float left, float right)
{
    return (left < right) ? left : right;
}

static bool LineFollower_TuningIsValid(
    const line_follower_tuning_t *tuning)
{
    if (tuning == 0) {
        return false;
    }

    return (tuning->deviation_filter_alpha > 0.0f) &&
           (tuning->deviation_filter_alpha <= 1.0f) &&
           (tuning->center_deadband >= 0.0f) &&
           (tuning->center_deadband <= 7.0f) &&
           (tuning->steer_kp_linear >= 0.0f) &&
           (tuning->steer_kp_quadratic >= 0.0f) &&
           (tuning->steer_kd >= 0.0f) &&
           (tuning->steering_limit_mm_s > 0.0f) &&
           (tuning->steering_step_mm_s > 0.0f) &&
           (tuning->curve_filter_alpha > 0.0f) &&
           (tuning->curve_filter_alpha <= 1.0f) &&
           (tuning->curve_full_deviation > 0.0f) &&
           (tuning->curve_full_deviation <= 7.0f) &&
           (tuning->target_limit_mm_s > 0.0f) &&
           (tuning->lost_speed_mm_s >= 0.0f) &&
           (tuning->lost_speed_mm_s <= tuning->target_limit_mm_s);
}

static bool LineFollower_RouteIsValid(const line_route_t *route)
{
    if (route == 0) {
        return false;
    }
    if ((route->target_distance_mm <= 0.0f) ||
        (route->cruise_speed_mm_s <= 0.0f) ||
        (route->curve_speed_mm_s <= 0.0f) ||
        (route->curve_speed_mm_s > route->cruise_speed_mm_s) ||
        (route->approach_speed_mm_s <= 0.0f) ||
        (route->approach_speed_mm_s > route->curve_speed_mm_s) ||
        (route->cruise_speed_mm_s > s_tuning.target_limit_mm_s) ||
        (route->decel_distance_mm <= route->brake_lead_mm) ||
        (route->brake_lead_mm < 0.0f) ||
        (route->overrun_distance_mm < 0.0f) ||
        (route->line_loss_grace_ms == 0U)) {
        return false;
    }
    if ((route->finish_mode != LINE_FINISH_BY_DISTANCE) &&
        (route->finish_mode != LINE_FINISH_BY_MARKER)) {
        return false;
    }
    if ((route->finish_mode == LINE_FINISH_BY_MARKER) &&
        ((route->marker_arm_distance_mm < 0.0f) ||
         (route->marker_arm_distance_mm > route->target_distance_mm) ||
         (route->marker_confirm_samples == 0U))) {
        return false;
    }
    return true;
}

static float LineFollower_CalculateBaseSpeed(float remaining_mm)
{
    float ramp;
    float span;

    if (remaining_mm >= s_route.decel_distance_mm) {
        return s_route.cruise_speed_mm_s;
    }
    if (remaining_mm <= s_route.brake_lead_mm) {
        return s_route.approach_speed_mm_s;
    }

    span = s_route.decel_distance_mm - s_route.brake_lead_mm;
    ramp = (remaining_mm - s_route.brake_lead_mm) / span;
    return s_route.approach_speed_mm_s +
           (s_route.cruise_speed_mm_s - s_route.approach_speed_mm_s) * ramp;
}

static float LineFollower_Abs(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float LineFollower_ApplyCurveSpeed(float distance_speed_mm_s)
{
    float curve_ratio = LineFollower_Clamp(
        s_curve_level / s_tuning.curve_full_deviation, 0.0f, 1.0f);
    float curve_speed = s_route.cruise_speed_mm_s -
        (s_route.cruise_speed_mm_s - s_route.curve_speed_mm_s) * curve_ratio;

    return LineFollower_Min(distance_speed_mm_s, curve_speed);
}

static float LineFollower_UpdateSteering(int16_t deviation)
{
    float effective_deviation;
    float error;
    float derivative = 0.0f;
    float steering_target;
    float steering_delta;

    s_filtered_deviation += s_tuning.deviation_filter_alpha *
        ((float)deviation - s_filtered_deviation);

    effective_deviation = s_filtered_deviation;
    if (LineFollower_Abs(effective_deviation) < s_tuning.center_deadband) {
        effective_deviation = 0.0f;
    }

    s_curve_level += s_tuning.curve_filter_alpha *
        (LineFollower_Abs(effective_deviation) - s_curve_level);

    error = -effective_deviation;
    if (s_has_previous_error) {
        derivative = (error - s_previous_error) / LINE_FOLLOWER_PERIOD_S;
    }

    steering_target = s_tuning.steer_kp_linear * error +
        s_tuning.steer_kp_quadratic * error * LineFollower_Abs(error) +
        s_tuning.steer_kd * derivative;
    steering_target = LineFollower_Clamp(
        steering_target,
        -s_tuning.steering_limit_mm_s,
        s_tuning.steering_limit_mm_s);

    steering_delta = LineFollower_Clamp(
        steering_target - s_steering_command,
        -s_tuning.steering_step_mm_s,
        s_tuning.steering_step_mm_s);
    s_steering_command += steering_delta;

    s_previous_error = error;
    s_has_previous_error = true;
    s_status.filtered_deviation = effective_deviation;
    s_status.curve_level = s_curve_level;
    return s_steering_command;
}

static void LineFollower_ClearCommand(line_follower_command_t *command)
{
    command->left_target_mm_s = 0.0f;
    command->right_target_mm_s = 0.0f;
    s_status.left_target_mm_s = 0.0f;
    s_status.right_target_mm_s = 0.0f;
    s_status.base_speed_mm_s = 0.0f;
}

static void LineFollower_SetTerminalState(line_follower_state_t state,
                                          line_follower_command_t *command)
{
    s_status.state = state;
    LineFollower_ClearCommand(command);
}

static bool LineFollower_UpdateMarker(const line_follower_input_t *input)
{
    if (!input->finish_marker_detected) {
        s_marker_departed = true;
        s_marker_confirm_count = 0U;
    }

    s_status.finish_marker_armed =
        s_marker_departed &&
        (input->distance_mm >= s_route.marker_arm_distance_mm);

    if (!s_status.finish_marker_armed || !input->finish_marker_detected) {
        return false;
    }

    if (s_marker_confirm_count < s_route.marker_confirm_samples) {
        s_marker_confirm_count++;
    }
    return (s_marker_confirm_count >= s_route.marker_confirm_samples);
}

void LineFollower_Init(void)
{
    s_tuning = s_default_tuning;
    LineFollower_Reset();
}

bool LineFollower_SetTuning(const line_follower_tuning_t *tuning)
{
    if (!LineFollower_TuningIsValid(tuning)) {
        return false;
    }

    s_tuning = *tuning;
    s_steering_command = LineFollower_Clamp(
        s_steering_command,
        -s_tuning.steering_limit_mm_s,
        s_tuning.steering_limit_mm_s);
    s_status.steering_mm_s = s_steering_command;
    return true;
}

void LineFollower_GetTuning(line_follower_tuning_t *tuning)
{
    if (tuning != 0) {
        *tuning = s_tuning;
    }
}

bool LineFollower_Start(const line_route_t *route, uint32_t now_ms)
{
    if (!LineFollower_RouteIsValid(route)) {
        return false;
    }

    s_route = *route;

    s_status.state = LINE_FOLLOWER_RUNNING;
    s_status.deviation = 0;
    s_status.filtered_deviation = 0.0f;
    s_status.curve_level = 0.0f;
    s_status.base_speed_mm_s = 0.0f;
    s_status.steering_mm_s = 0.0f;
    s_status.left_target_mm_s = 0.0f;
    s_status.right_target_mm_s = 0.0f;
    s_status.distance_mm = 0.0f;
    s_status.remaining_mm = route->target_distance_mm;
    s_status.elapsed_ms = 0U;
    s_status.line_loss_ms = 0U;
    s_status.finish_marker_armed = false;

    s_start_ms = now_ms;
    s_last_valid_line_ms = now_ms;
    s_marker_confirm_count = 0U;
    s_has_valid_line = false;
    s_marker_departed = false;
    s_filtered_deviation = 0.0f;
    s_curve_level = 0.0f;
    s_steering_command = 0.0f;
    s_previous_error = 0.0f;
    s_has_previous_error = false;
    return true;
}

line_follower_state_t LineFollower_Update20ms(
    const line_follower_input_t *input,
    line_follower_command_t *command)
{
    float base_speed;
    float steering;
    float steering_limit;

    if ((input == 0) || (command == 0)) {
        if (command != 0) {
            LineFollower_ClearCommand(command);
        }
        s_status.state = LINE_FOLLOWER_FAULT_ROUTE;
        return s_status.state;
    }

    if (s_status.state != LINE_FOLLOWER_RUNNING) {
        LineFollower_ClearCommand(command);
        return s_status.state;
    }

    s_status.deviation = input->deviation;
    s_status.distance_mm = input->distance_mm;
    s_status.remaining_mm = s_route.target_distance_mm - input->distance_mm;
    s_status.elapsed_ms = input->now_ms - s_start_ms;

    if ((s_route.route_timeout_ms != 0U) &&
        (s_status.elapsed_ms >= s_route.route_timeout_ms)) {
        LineFollower_SetTerminalState(LINE_FOLLOWER_FAULT_ROUTE, command);
        return s_status.state;
    }

    if (s_route.finish_mode == LINE_FINISH_BY_DISTANCE) {
        if (s_status.remaining_mm <= s_route.brake_lead_mm) {
            LineFollower_SetTerminalState(LINE_FOLLOWER_ARRIVED, command);
            return s_status.state;
        }
    } else {
        if (LineFollower_UpdateMarker(input)) {
            LineFollower_SetTerminalState(LINE_FOLLOWER_ARRIVED, command);
            return s_status.state;
        }
        if (input->distance_mm >=
            (s_route.target_distance_mm + s_route.overrun_distance_mm)) {
            LineFollower_SetTerminalState(LINE_FOLLOWER_FAULT_ROUTE, command);
            return s_status.state;
        }
    }

    if (input->line_valid) {
        steering = LineFollower_UpdateSteering(input->deviation);
        s_status.steering_mm_s = steering;
        s_status.line_loss_ms = 0U;
        s_last_valid_line_ms = input->now_ms;
        s_has_valid_line = true;
    } else {
        if (!s_has_valid_line) {
            LineFollower_SetTerminalState(LINE_FOLLOWER_FAULT_LINE, command);
            return s_status.state;
        }

        s_status.line_loss_ms = input->now_ms - s_last_valid_line_ms;
        if (s_status.line_loss_ms >= s_route.line_loss_grace_ms) {
            LineFollower_SetTerminalState(LINE_FOLLOWER_FAULT_LINE, command);
            return s_status.state;
        }

        steering = s_status.steering_mm_s;
    }

    base_speed = LineFollower_CalculateBaseSpeed(s_status.remaining_mm);
    base_speed = LineFollower_ApplyCurveSpeed(base_speed);

    if (!input->line_valid) {
        base_speed = LineFollower_Min(base_speed,
                                      s_tuning.lost_speed_mm_s);
    }

    steering_limit = LineFollower_Min(s_tuning.steering_limit_mm_s,
                                      base_speed);
    steering = LineFollower_Clamp(steering,
                                  -steering_limit,
                                  steering_limit);

    command->left_target_mm_s = LineFollower_Clamp(
        base_speed - steering, 0.0f, s_tuning.target_limit_mm_s);
    command->right_target_mm_s = LineFollower_Clamp(
        base_speed + steering, 0.0f, s_tuning.target_limit_mm_s);

    s_status.base_speed_mm_s = base_speed;
    s_status.steering_mm_s = steering;
    s_status.left_target_mm_s = command->left_target_mm_s;
    s_status.right_target_mm_s = command->right_target_mm_s;
    return s_status.state;
}

void LineFollower_Reset(void)
{
    s_status.state = LINE_FOLLOWER_IDLE;
    s_status.deviation = 0;
    s_status.filtered_deviation = 0.0f;
    s_status.curve_level = 0.0f;
    s_status.base_speed_mm_s = 0.0f;
    s_status.steering_mm_s = 0.0f;
    s_status.left_target_mm_s = 0.0f;
    s_status.right_target_mm_s = 0.0f;
    s_status.distance_mm = 0.0f;
    s_status.remaining_mm = 0.0f;
    s_status.elapsed_ms = 0U;
    s_status.line_loss_ms = 0U;
    s_status.finish_marker_armed = false;

    s_start_ms = 0U;
    s_last_valid_line_ms = 0U;
    s_marker_confirm_count = 0U;
    s_has_valid_line = false;
    s_marker_departed = false;
    s_filtered_deviation = 0.0f;
    s_curve_level = 0.0f;
    s_steering_command = 0.0f;
    s_previous_error = 0.0f;
    s_has_previous_error = false;
}

void LineFollower_GetStatus(line_follower_status_t *status)
{
    if (status != 0) {
        *status = s_status;
    }
}
