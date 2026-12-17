#ifndef __MOTOR_DRI_H__
#define __MOTOR_DRI_H__

#include "main.h"
#include "tim.h"
#include "foc_param.h"

void motor_driver_init(void);
void motor_driver_disable(void);
void motor_driver_enable(void);
void motor_drive_pwm_update(Foc_t* foc_param);

#endif