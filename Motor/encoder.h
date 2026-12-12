#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

typedef struct {
    int32_t left;   /* 左轮累计计数，前进方向为正。 */
    int32_t right;  /* 右轮累计计数，前进方向为正。 */
} encoder_counts_t;

/* 在 SYSCFG_DL_init() 后、打开全局中断前调用。 */
void Encoder_Init(void);

/* 原子读取左右累计计数，供速度/里程反馈层统一采样。 */
void Encoder_Read(encoder_counts_t *counts);

/* 原子清零底层累计计数；正常行程重置请使用 WheelFeedback_ResetOdometer()。 */
void Encoder_Reset(void);

#endif /* ENCODER_H */
