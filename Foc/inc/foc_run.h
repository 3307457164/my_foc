#ifndef __FOC_RUN_H__
#define __FOC_RUN_H__

#include "main.h"
#include "foc_param.h"
#include "board.h"
#include "motor_driver.h"
#include "foc_transform.h"
#include "foc_svpwm.h"
#include "encoder.h"
#include "foc_pid.h"
#include "current_sense.h"

extern Foc_t g_foc;

void foc_run_init();
uint8_t foc_align_rotor(void);
#endif
