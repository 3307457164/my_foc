#ifndef __FOC_PID_H__
#define __FOC_PID_H__

#include "main.h"

typedef struct 
{
    float kp;
    float ki;
    float kd;

    float sample_time;/*调用周期*/

    /*输出限幅*/
    float out_max;
    float out_min;

    /*运行值*/
    float target;//目标值
    float feedback;//反馈值
    float error_last;//上一次的误差值(微分用)
    float error;//误差
    float integral;//积分累加器
    float output;//输出

}Pid_t;

void pid_init(Pid_t *pid, float kp, float ki, float kd, float sample_time,float out_min, float out_max);
void pid_reset(Pid_t *pid);
void pid_update(Pid_t *pid);
#endif