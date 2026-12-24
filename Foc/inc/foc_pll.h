#ifndef __FOC_PLL_H__
#define __FOC_PLL_H__

#include "foc_param.h"

/* ---------------- 锁相环整定参数 ----------------
   闭环特征方程 s² + Kp·s + Ki = 0，写成标准二阶 s² + 2ζωn·s + ωn² = 0
   所以 Kp = 2ζωn ， Ki = ωn²
   带宽 ωn = 600 rad/s ≈ 95Hz，阻尼比 ζ = 1（临界阻尼，不超调） */
#define PLL_WN        600.0f
#define PLL_KP        (2.0f * PLL_WN)     /* 1200   */
#define PLL_KI        (PLL_WN * PLL_WN)   /* 360000 */
#define PLL_EMF_MIN   0.05f  /* 反电动势小于它就不锁相(电机没转/太慢) */

#define PLL_SPD_FC    30.0f    /* 转速输出低通截止(Hz) */
#define PLL_SPD_ALPHA  (TWO_PI * PLL_SPD_FC * CURRENT_LOOP_TS / (1.0f + TWO_PI * PLL_SPD_FC * CURRENT_LOOP_TS))

typedef struct
{
    float   theta;      /* 锁相得到的电角度(rad) [0,2π) */
    float   omega;      /* 锁相得到的电角速度(rad/s) */
    float   omega_filt; /* 滤过的，对外用这个 */
    float   integ;      /* 环路积分器 */
    uint8_t locked;     /* 是否已锁定 */
} Pll_t;

extern Pll_t g_pll;

void pll_init(Pll_t *pll);
void pll_update(Pll_t *pll, float e_alpha, float e_beta);

#endif
