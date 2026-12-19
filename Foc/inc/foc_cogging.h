#ifndef __FOC_COGGING_H__
#define __FOC_COGGING_H__

#include "foc_param.h"

#define COGGING_LUT_SIZE          720U      /* 360° / 0.5° = 720 个点 */
#define COGGING_LUT_MAX_IQ        0.12f     /* 单点保持电流限幅(A) */
#define COGGING_IQ_TOTAL_MAX      0.50f     /* iq_ref 总限幅(A) */

/* 标定参数：低速匀速扫描，不放大任何环路增益 */
#define COGGING_CAL_SPEED_DEG_S   30.0f     /* 扫描速度 30°/s = 5 rpm */
#define COGGING_CAL_MARGIN_DEG    30.0f     /* 起止各留 30° 不采样，避开加减速段 */
#define COGGING_CAL_SAMPLE_SPAN_DEG 380.0f  /* 采样段比 360° 多 20°，多覆盖一次保证没有空格 */
#define COGGING_CAL_STEP_DEG      (COGGING_CAL_SPEED_DEG_S * CURRENT_LOOP_TS) /* 每个控制周期目标增量 */
#define COGGING_CAL_SAMPLE_DIV    4U        /* 每 4 个中断采一次 iq(5kHz) */

extern float g_cogging_lut[COGGING_LUT_SIZE];

void foc_cogging_init(void);
uint8_t foc_cogging_calibrate(void);
void foc_cogging_isr_tick(void);
void foc_cogging_dump(void);

/* 运行时前馈：开关 + 按对齐机械角查表(线性插值) */
void foc_cogging_enable(uint8_t en);
uint8_t foc_cogging_is_enabled(void);
float foc_cogging_get(float mech_angle_aligned);

#endif
