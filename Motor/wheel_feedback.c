#include "wheel_feedback.h"

#include "encoder.h"
#include "../Config/drive_config.h"

static wheel_feedback_t s_feedback;
static int32_t s_last_left_count;
static int32_t s_last_right_count;
static int32_t s_left_history[WHEEL_FEEDBACK_FILTER_SAMPLES];
static int32_t s_right_history[WHEEL_FEEDBACK_FILTER_SAMPLES];
static int32_t s_left_history_sum;
static int32_t s_right_history_sum;
static uint8_t s_history_index;
static uint8_t s_valid_samples;

/* 清空 5 个采样点，避免新的行程混入旧速度。 */
static void WheelFeedback_ClearFilter(void)
{
    uint8_t index;

    for (index = 0U; index < WHEEL_FEEDBACK_FILTER_SAMPLES; index++) {
        s_left_history[index] = 0;
        s_right_history[index] = 0;
    }

    s_left_history_sum = 0;
    s_right_history_sum = 0;
    s_history_index = 0U;
    s_valid_samples = 0U;
}

static float WheelFeedback_CalculateSpeed(int32_t history_sum)
{
    float window_seconds;

    if (s_valid_samples == 0U) {
        return 0.0f;
    }

    window_seconds = ((float)s_valid_samples * (float)WHEEL_FEEDBACK_PERIOD_MS)
                     / 1000.0f;
    return ((float)history_sum * WHEEL_MM_PER_COUNT) / window_seconds;
}

static void WheelFeedback_SetBaseline(void)
{
    encoder_counts_t counts;

    /* 只在这里读取一次，使左右轮数据属于同一采样时刻。 */
    Encoder_Read(&counts);
    s_last_left_count = counts.left;
    s_last_right_count = counts.right;

    s_feedback.left.count = counts.left;
    s_feedback.right.count = counts.right;
    s_feedback.left.delta_count = 0;
    s_feedback.right.delta_count = 0;
    s_feedback.left.speed_mm_s = 0.0f;
    s_feedback.right.speed_mm_s = 0.0f;
    s_feedback.left.distance_mm = 0.0f;
    s_feedback.right.distance_mm = 0.0f;
    s_feedback.vehicle_distance_mm = 0.0f;

    WheelFeedback_ClearFilter();
}

void WheelFeedback_Init(void)
{
    WheelFeedback_SetBaseline();
}

void WheelFeedback_Update20ms(void)
{
    encoder_counts_t counts;
    int32_t left_delta;
    int32_t right_delta;

    Encoder_Read(&counts);

    /* 累计 count 的差值就是本 20 ms 内的带方向位移。 */
    left_delta = counts.left - s_last_left_count;
    right_delta = counts.right - s_last_right_count;
    s_last_left_count = counts.left;
    s_last_right_count = counts.right;

    /* 用滚动和实现 5 点滑动平均，无需每次遍历整个窗口。 */
    s_left_history_sum -= s_left_history[s_history_index];
    s_right_history_sum -= s_right_history[s_history_index];
    s_left_history[s_history_index] = left_delta;
    s_right_history[s_history_index] = right_delta;
    s_left_history_sum += left_delta;
    s_right_history_sum += right_delta;

    if (s_valid_samples < WHEEL_FEEDBACK_FILTER_SAMPLES) {
        s_valid_samples++;
    }
    s_history_index++;
    if (s_history_index >= WHEEL_FEEDBACK_FILTER_SAMPLES) {
        s_history_index = 0U;
    }

    s_feedback.left.count = counts.left;
    s_feedback.right.count = counts.right;
    s_feedback.left.delta_count = left_delta;
    s_feedback.right.delta_count = right_delta;
    s_feedback.left.speed_mm_s = WheelFeedback_CalculateSpeed(s_left_history_sum);
    s_feedback.right.speed_mm_s = WheelFeedback_CalculateSpeed(s_right_history_sum);
    /* 单轮位移带符号；车体位移取左右轮位移平均。 */
    s_feedback.left.distance_mm += (float)left_delta * WHEEL_MM_PER_COUNT;
    s_feedback.right.distance_mm += (float)right_delta * WHEEL_MM_PER_COUNT;
    s_feedback.vehicle_distance_mm = (s_feedback.left.distance_mm
                                      + s_feedback.right.distance_mm) * 0.5f;
}

void WheelFeedback_Get(wheel_feedback_t *out)
{
    if (out != 0) {
        *out = s_feedback;
    }
}

void WheelFeedback_ResetOdometer(void)
{
    WheelFeedback_SetBaseline();
}
