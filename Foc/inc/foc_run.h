#ifndef __FOC_RUN_H__
#define __FOC_RUN_H__

#include "main.h"
#include "foc_param.h"
#include "board.h"
#include "motor_driver.h"
#include "foc_transform.h"
#include "foc_svpwm.h"
#include "foc_cogging.h"
#include "encoder.h"
#include "foc_pid.h"
#include "current_sense.h"
#include "foc_profile.h"
#include "foc_observer.h"
#include "foc_pll.h"


extern Foc_t g_foc;
extern Pid_t g_pid_id;
extern Pid_t g_pid_iq;
extern Pid_t g_pid_pos;
extern Pid_t g_pid_speed;

void foc_run_init();
uint8_t foc_align_rotor(void);
#endif
