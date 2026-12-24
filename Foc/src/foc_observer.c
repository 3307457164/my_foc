#include "foc_observer.h"
#include <math.h>

Emf_Obs_t g_emf_obs;

/**
 * @brief 反电动势观测器初始化
 * @param obs 观测器结构体实例指针
 */
void emf_obs_init(Emf_Obs_t *obs)
{
    obs->i_hat_alpha = 0.0f;
    obs->i_hat_beta  = 0.0f;
    obs->e_hat_alpha = 0.0f;
    obs->e_hat_beta  = 0.0f;
    obs->theta       = 0.0f;
    obs->omega       = 0.0f;
}

/**
 * @brief 观测器更新角度
 * @param obs 观测器结构体实例
 * @param v_alpha 实际alpha电压
 * @param v_beta  实际beta电压
 * @param i_alpha 实际alpha电流
 * @param i_beta  实际beta电流
 */
void emf_obs_update(Emf_Obs_t *obs, float v_alpha, float v_beta, float i_alpha, float i_beta)
{
    /* err = 假电机电流 - 真实电流 */
    float err_alpha = obs->i_hat_alpha - i_alpha;
    float err_beta  = obs->i_hat_beta  - i_beta;

    /* 第 1 路：假电机往前推一步（K1 把电流差往回摁）
       di_α/dt = (v_α − R·i_α − e_α) / L，乘 Ts 得这一拍电流增量 */
    obs->i_hat_alpha += (CURRENT_LOOP_TS / EMF_OBS_L) * (v_alpha - MOTOR_RS * obs->i_hat_alpha - obs->e_hat_alpha - EMF_OBS_K1 * err_alpha);
    obs->i_hat_beta  += (CURRENT_LOOP_TS / EMF_OBS_L) * (v_beta  - MOTOR_RS * obs->i_hat_beta  - obs->e_hat_beta  - EMF_OBS_K1 * err_beta);

    /* 第 2 路：拿电流差去修反电动势估计 */
    obs->e_hat_alpha += CURRENT_LOOP_TS * EMF_OBS_K2 * err_alpha;
    obs->e_hat_beta  += CURRENT_LOOP_TS * EMF_OBS_K2 * err_beta;

    /* 出结果：反电动势超前磁极 90°，退 90° 后指向磁极 */
    obs->theta = atan2f(-obs->e_hat_alpha, obs->e_hat_beta);
    if (obs->theta < 0.0f) obs->theta += TWO_PI;

    obs->omega = sqrtf(obs->e_hat_alpha * obs->e_hat_alpha + obs->e_hat_beta * obs->e_hat_beta) / MOTOR_FLUX_LAMBDA;
}
