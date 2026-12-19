#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "main.h"
#include "tim.h"
#include "foc_param.h"
#include "motor.h"

/* ============ AB 增量编码器（TIM3 硬件编码器接口）============
 * PB4 -> TIM3_CH1(A相)
 * PB5 -> TIM3_CH2(B相)
 * 编码器模式 TI1 and TI2 => 4 倍频
 */

#define ENCODER_CPR 4096 /* 每圈机械圈计数值 (1024线*4倍频) */

#define ENCODER_SAMPLE_HZ     20000.0f   /* encoder_update 调用频率 = 控制频率(定时器中断频率20k) */
#define ENCODER_SPEED_TICKS   40         /* 速度窗口长度：多少个控制周期更新一次 */
#define ENCODER_SPEED_LPF_ALPHA   0.386f /* 一阶低通系数，截止 ≈50Hz（窗口 2ms 时） */
#define ENCODER_SPEED_DT      (ENCODER_SPEED_TICKS / ENCODER_SAMPLE_HZ)  /* 窗口时长(s) */

typedef struct
{
    TIM_HandleTypeDef *htim; /* 绑定的定时器 */
    uint16_t cpr;            /* 每圈计数 */
    uint8_t pole_pairs;      /* 极对数 */

    int8_t dir;        /* 方向修正: +1 / -1 */
    float zero_offset; /* 电角度零点对应的机械角(rad) */

    int32_t total; /* 累计计数(支持多圈) */
    int32_t delta; /* 本次相对上次的增量 */
    uint16_t last; /* 上次原始计数 */

    /*通过编码器计算速度相关成员变量*/
    int32_t  spd_count;     /* 速度窗口内累计的编码器计数 */
    uint16_t spd_tick;      /* 速度窗口内已过的控制周期数(0~ENCODER_SPEED_TICKS) */
    float    speed;         /* 机械角速度(rad/s)，带符号 */
    float    speed_filt;    /* 机械角速度(rad/s)，低通后（对外用这个） */
} Encoder_t;

extern Encoder_t g_kth7823;

void encoder_init(Encoder_t* enc,TIM_HandleTypeDef* htim,uint16_t cpr,uint8_t pole_pairs);
void encoder_update(Encoder_t *enc);
int32_t encoder_get_delta(const Encoder_t *enc);
int32_t encoder_get_total(const Encoder_t *enc);
float encoder_get_mech_angle(const Encoder_t *enc);
float encoder_get_mech_angle_total(const Encoder_t* enc);
float encoder_get_mech_angle_aligned(const Encoder_t *enc);
float encoder_get_elec_angle(const Encoder_t *enc);
void encoder_set_dir(Encoder_t *enc, int8_t dir);
void encoder_set_zero(Encoder_t *enc);
float encoder_get_mech_speed(const Encoder_t *enc);
float encoder_get_elec_speed(const Encoder_t *enc);
float encoder_get_speed_rpm(const Encoder_t *enc);

#endif
