#ifndef __FOC_TRANSF_H__
#define __FOC_TRANSF_H__

#include "math.h"
#include "foc_param.h"

void inv_park(Foc_t* foc_param);
void inv_clarke(Foc_t* foc_param);
void clarke(Foc_t* foc_param, float iu, float iv, float iw);
void park(Foc_t* foc_param);
#endif