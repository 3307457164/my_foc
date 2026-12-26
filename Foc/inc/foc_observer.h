#ifndef __FOC_OBSERVER_H__
#define __FOC_OBSERVER_H__

#include "foc_param.h"

/* ---------------- 观测器整定参数 ---------------- */
#define EMF_OBS_WO          6000.0f /* 观测器带宽(rad/s)，约为电流环带宽 3140rad/s 的 2 倍 */
#define EMF_OBS_L           (0.5f * (MOTOR_LD + MOTOR_LQ))   /* 平均电感 1.5mH */
#define EMF_OBS_K1          (2.0f * EMF_OBS_WO * EMF_OBS_L - MOTOR_RS) /* 2×带宽×平均电感−相电阻 = 7.9Ω */
#define EMF_OBS_K2          (EMF_OBS_L * EMF_OBS_WO * EMF_OBS_WO)     /* 平均电感×带宽² = 54000 */
#define MOTOR_FLUX_LAMBDA   (EMF_KE / MOTOR_POLE_PAIRS)      /* 永磁体磁链 7.36mWb(实测 EMF_KE 折算) */

typedef struct
{
    /* 内部状态 */
    float i_hat_alpha; /* 估计电流α分量 */
    float i_hat_beta;  /* 估计电流β分量 */
    float e_hat_alpha; /* 估计反电动势α分量 */
    float e_hat_beta;  /* 估计反电动势β分量 */

    float theta;       /* 估计电角度[0,2π] */
    float omega;       /* 估计电角速度(rad/s) */
} Emf_Obs_t;

extern Emf_Obs_t g_emf_obs;

void emf_obs_init(Emf_Obs_t *obs);
void emf_obs_update(Emf_Obs_t *obs, float v_alpha, float v_beta, float i_alpha, float i_beta);

#endif
