#include "foc_pll.h"
#include <math.h>

Pll_t g_pll;

void pll_init(Pll_t *pll)
{
    pll->theta      = 0.0f;
    pll->omega      = 0.0f;
    pll->omega_filt = 0.0f;
    pll->integ      = 0.0f;
    pll->locked     = 0u;
}

/**
 * @brief 反电动势锁相环：从 ê 矢量的相位里把角度和转速"锁"出来
 * @param pll     PLL 实例
 * @param e_alpha 观测器估的反电动势 α 分量
 * @param e_beta  观测器估的反电动势 β 分量
 * @note  为什么要它：|ê|/λm 这种"幅值除系数"的转速算法对电压残差极其敏感
 *        (0.1V 就对应 50rpm)。而角度不受幅值误差影响，从角度里求频率才干净。
 */
void pll_update(Pll_t *pll, float e_alpha, float e_beta)
{
    float c, s, mag, err;

    /* 反电动势幅值(模长) */
    mag = sqrtf(e_alpha * e_alpha + e_beta * e_beta);

    /* 反电动势太小 → 电机没转/太慢，清零，等下次转起来重新锁 */
    if (mag < PLL_EMF_MIN)
    {
        pll->theta  = 0.0f;
        pll->omega  = 0.0f;
        pll->integ  = 0.0f;
        pll->locked = 0u;
        return;
    }

    /* 第一次拿到有效反电动势：直接用 atan2 初始化角度，
       省掉"从零慢慢转过去"的锁定过程 */
    if (!pll->locked)
    {
        pll->theta = atan2f(-e_alpha, e_beta);
        if (pll->theta < 0.0f) pll->theta += TWO_PI;
        pll->omega  = 0.0f;
        pll->integ  = 0.0f;
        pll->locked = 1u;
    }

    c = cosf(pll->theta);
    s = sinf(pll->theta);

    /* 鉴相器：err = sin(θe − θ̂)
       把 e_α=−ωλ·sinθe、e_β=+ωλ·cosθe 代进去可得
         −e_α·c − e_β·s = ωλ·sin(θe − θ̂)
       再除以 |ê| 归一化(也就是只剩sin(θe − θ̂)) → 环路增益不随转速变 */
    err = (-e_alpha * c - e_beta * s) / mag;

    /* 环路滤波(PI) → 电角速度 */
    pll->integ += err * CURRENT_LOOP_TS;
    pll->omega  = PLL_KP * err + PLL_KI * pll->integ;
    /* 转速输出低通：环路照样快，但读数干净 */
    pll->omega_filt += PLL_SPD_ALPHA * (pll->omega - pll->omega_filt);
    /* 压控振荡器(积分) → 角度 */
    pll->theta += pll->omega * CURRENT_LOOP_TS;
    if (pll->theta >= TWO_PI)      pll->theta -= TWO_PI;
    else if (pll->theta < 0.0f)    pll->theta += TWO_PI;
}
