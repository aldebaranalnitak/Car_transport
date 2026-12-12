#ifndef WHEEL_FEEDBACK_H
#define WHEEL_FEEDBACK_H

#include <stdint.h>

/* 单个车轮在最近一次采样后的反馈数据。 */
typedef struct {
    int32_t count;          /* 编码器累计计数，带方向。 */
    int32_t delta_count;    /* 最近一个 20 ms 周期的计数增量。 */
    float speed_mm_s;       /* 5 点滑动平均后的轮速，单位 mm/s。 */
    float distance_mm;      /* 从里程重置开始的带符号单轮位移，单位 mm。 */
} wheel_state_t;

/* 左右轮反馈及由两轮平均得到的车体带符号位移。 */
typedef struct {
    wheel_state_t left;
    wheel_state_t right;
    float vehicle_distance_mm;
} wheel_feedback_t;

/* 在 Encoder_Init() 后调用，建立当前编码器计数基线。 */
void WheelFeedback_Init(void);

/* 每 20 ms 调用一次，读取一次编码器并更新速度、单轮位移和车体位移。 */
void WheelFeedback_Update20ms(void);

/* 复制当前反馈快照；该函数不读取硬件，也不改变内部状态。 */
void WheelFeedback_Get(wheel_feedback_t *out);

/* 从当前计数位置开始新的行程，同时清空速度滤波窗口。 */
void WheelFeedback_ResetOdometer(void);

#endif /* WHEEL_FEEDBACK_H */
