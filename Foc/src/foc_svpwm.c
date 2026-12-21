#include "foc_svpwm.h"
#include <math.h>

static float deadtime_gain(float iref)
{
    float k = iref / DEADTIME_CURRENT_FULL;
    if (k > 1.0f)  k = 1.0f;
    if (k < -1.0f) k = -1.0f;
    return k;
}

void deadtime_compensate(Foc_t* foc_param)
{
    float c = cosf(foc_param->theta);
    float s = sinf(foc_param->theta);

    /* 用总电流给定(外环输出 + 齿槽前馈)，与真正送进电流环的参考一致 */
    float ialpha = foc_param->id_target * c - foc_param->iq_ref * s;
    float ibeta  = foc_param->id_target * s + foc_param->iq_ref * c;
    
    float iu = ialpha;
    float iv = -0.5f * ialpha + SQRT3_OVER_2 * ibeta;
    float iw = -0.5f * ialpha - SQRT3_OVER_2 * ibeta;

    foc_param->vu_raw += DEADTIME_COMP_VOLT * deadtime_gain(iu);
    foc_param->vv_raw += DEADTIME_COMP_VOLT * deadtime_gain(iv);
    foc_param->vw_raw += DEADTIME_COMP_VOLT * deadtime_gain(iw);
}

static float svpwm_limit(float duty)
{
    if (duty < 0.0f) return 0.0f;
    if (duty > 1.0f) return 1.0f;
    return duty;
}

void svpwm_calc(Foc_t* foc_param, float vbus)
{
    float max, min, offset;

    if (vbus < 1.0f) vbus = 1.0f;

    max = foc_param->vu_raw;
    if (foc_param->vv_raw > max) max = foc_param->vv_raw;
    if (foc_param->vw_raw > max) max = foc_param->vw_raw;

    min = foc_param->vu_raw;
    if (foc_param->vv_raw < min) min = foc_param->vv_raw;
    if (foc_param->vw_raw < min) min = foc_param->vw_raw;

    offset = -0.5f * (max + min);

    foc_param->vu_mod = foc_param->vu_raw + offset;
    foc_param->vv_mod = foc_param->vv_raw + offset;
    foc_param->vw_mod = foc_param->vw_raw + offset;

    foc_param->duty_u = svpwm_limit(foc_param->vu_mod / vbus + 0.5f);
    foc_param->duty_v = svpwm_limit(foc_param->vv_mod / vbus + 0.5f);
    foc_param->duty_w = svpwm_limit(foc_param->vw_mod / vbus + 0.5f);
}