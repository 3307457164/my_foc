#include "foc_transform.h"

/**
 * @brief 反帕克变换
 * @param foc_param 
 */
void inv_park(Foc_t* foc_param)
{
    // 只各调用一次，存入临时变量
    float c = cosf(foc_param->theta);
    float s = sinf(foc_param->theta);
    
    foc_param->valpha = foc_param->vd * c - foc_param->vq * s;
    foc_param->vbeta  = foc_param->vd * s + foc_param->vq * c;
}

/**
 * @brief 反克拉克变换
 * @param foc_param 
 */
void inv_clarke(Foc_t* foc_param)
{
    foc_param->vu_raw = foc_param->valpha;
    foc_param->vv_raw = -0.5f * foc_param->valpha + SQRT3_OVER_2 * foc_param->vbeta;
    foc_param->vw_raw = -0.5f * foc_param->valpha - SQRT3_OVER_2 * foc_param->vbeta;
}


/* 正向克拉克:三相电流 -> αβ,和 inv_clarke 互逆(幅值不变型) */
void clarke(Foc_t* foc_param, float iu, float iv, float iw)
{
    foc_param->ialpha = (2.0f / 3.0f) * (iu - 0.5f * iv - 0.5f * iw);
    foc_param->ibeta  = (iv - iw) / SQRT3;
}

/* 正向帕克:αβ -> dq,和 inv_park 互逆 */
void park(Foc_t* foc_param)
{
    float c = cosf(foc_param->theta);
    float s = sinf(foc_param->theta);

    foc_param->id =  foc_param->ialpha * c + foc_param->ibeta * s;
    foc_param->iq = -foc_param->ialpha * s + foc_param->ibeta * c;
}