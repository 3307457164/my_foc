#include "foc_svpwm.h"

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