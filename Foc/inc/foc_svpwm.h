#ifndef __FOC_SVPWM_H__
#define __FOC_SVPWM_H__

#include "foc_param.h"
#include "foc_transform.h"

void svpwm_calc(Foc_t* foc_param, float vbus);
void deadtime_compensate(Foc_t* foc_param);
#endif