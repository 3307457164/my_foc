#include "foc_pid.h"

void pid_init(Pid_t *pid, float kp, float ki, float kd, float sample_time,float out_min, float out_max)
{
    pid->kp          = kp;
    pid->ki          = ki;
    pid->kd          = kd;
    pid->sample_time = sample_time;
    pid->out_max     = out_max;
    pid->out_min     = out_min;

    pid_reset(pid);
}

void pid_reset(Pid_t *pid)
{
    pid->target     = 0.0f;
    pid->feedback   = 0.0f;
    pid->error_last = 0.0f;
    pid->error      = 0.0f;
    pid->integral   = 0.0f;
    pid->output     = 0.0f;
}

void pid_update(Pid_t *pid)
{
    float derivative;

    /* 1. 误差 = 目标 - 反馈 */
    pid->error = pid->target - pid->feedback;

    /* 2. 误差累积(积分) */
    pid->integral += pid->error * pid->sample_time;

    /* 3. 误差变化率(微分) */
    derivative = (pid->error - pid->error_last) / pid->sample_time;
    pid->error_last = pid->error;

    /* 4. 还没限幅的输出 */
    pid->output = pid->kp * pid->error + pid->ki * pid->integral + pid->kd * derivative;

    /* 5. 限幅 + 抗积分饱和：顶到头就把这一拍的积分退回去 */
    if (pid->output > pid->out_max)
    {
        pid->output = pid->out_max;
        pid->integral -= pid->error * pid->sample_time;
    }
    else if (pid->output < pid->out_min)
    {
        pid->output = pid->out_min;
        pid->integral -= pid->error * pid->sample_time;
    }
}
