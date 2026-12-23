#include "foc_profile.h"
#include "encoder.h"
#include "math.h"

Profile_t g_profile;

/* 规划器用的位置轴：多圈连续弧度，不会在过 2π 时跳回 0 */
float profile_get_pos(void)
{
    return encoder_get_mech_angle_total(&g_kth7823);
}

void profile_init(Profile_t *p, float v_max, float a_max)
{
    p->v_max = v_max;
    p->a_max = a_max;

    p->start_pos = 0.0f;
    p->dir       = 1.0f;
    p->dist      = 0.0f;
    p->t_acc     = 0.0f;
    p->t_cruise  = 0.0f;
    p->t_total   = 0.0f;
    p->v_peak    = 0.0f;

    p->t            = 0.0f;
    p->theta_target = 0.0f;
    p->omega_target = 0.0f;
    p->alpha_target = 0.0f;

    p->start_request = 0;
    p->start_delta   = 0.0f;
    p->running       = 0;
}

/* delta_pos < 0 反转，单位 rad */
void profile_start(Profile_t *p, float now_pos, float delta_pos)
{
    float d = fabsf(delta_pos);
    float t1;

    p->start_pos    = now_pos;
    p->dir          = (delta_pos < 0.0f) ? -1.0f : 1.0f;
    p->dist         = d;
    p->t            = 0.0f;
    p->theta_target = now_pos;
    p->omega_target = 0.0f;
    p->alpha_target = 0.0f;

    /* 零位移 / 参数非法 / 小到执行不动：直接算到位 */
    if ((d <= PROFILE_MIN_DELTA) || (p->a_max <= 0.0f) || (p->v_max <= 0.0f))
    {
        p->t_acc    = 0.0f;
        p->t_cruise = 0.0f;
        p->t_total  = 0.0f;
        p->v_peak   = 0.0f;
        p->dist     = 0.0f;
        p->running  = 0;
        return;
    }

    t1 = p->v_max / p->a_max;      /* 从 0 加到 Vmax 要多久 */

    if (p->a_max * t1 * t1 >= d)   /* 到不了 Vmax：三角形 */
    {
        t1 = sqrtf(d / p->a_max);
        p->v_peak   = p->a_max * t1;
        p->t_acc    = t1;
        p->t_cruise = 0.0f;
        p->t_total  = 2.0f * t1;
    }
    else                           /* 梯形：加速 + 匀速 + 减速 */
    {
        float d_acc = 0.5f * p->a_max * t1 * t1;
        p->v_peak   = p->v_max;
        p->t_acc    = t1;
        p->t_cruise = (d - 2.0f * d_acc) / p->v_max;
        p->t_total  = 2.0f * t1 + p->t_cruise;
    }

    p->running = 1;
}

/* 往前推一拍，dt = 位置环周期(当前 4ms) */
void profile_update(Profile_t *p, float dt)
{
    float s;
    float t_cruise_end;

    if (!p->running)
    {
        p->theta_target = p->start_pos + p->dir * p->dist;
        p->omega_target = 0.0f;
        p->alpha_target = 0.0f;
        return;
    }

    p->t += dt;
    t_cruise_end = p->t_acc + p->t_cruise;

    if (p->t < p->t_acc)
    {
        /* 加速段：a = +A */
        p->alpha_target =  p->a_max;
        p->omega_target =  p->a_max * p->t;
        s               =  0.5f * p->a_max * p->t * p->t;
    }
    else if (p->t < t_cruise_end)
    {
        /* 匀速段：a = 0 */
        float td = p->t - p->t_acc;
        p->alpha_target = 0.0f;
        p->omega_target = p->v_peak;
        s               = 0.5f * p->a_max * p->t_acc * p->t_acc + p->v_peak * td;
    }
    else if (p->t < p->t_total)
    {
        /* 减速段：走的距离 = 总距离 - 剩余时间的刹车距离 */
        float td   = p->t - t_cruise_end;
        float trem = p->t_total - p->t;
        p->alpha_target = -p->a_max;
        p->omega_target =  p->v_peak - p->a_max * td;
        s               =  p->dist - 0.5f * p->a_max * trem * trem;
    }
    else
    {
        /* 到位 */
        p->alpha_target = 0.0f;
        p->omega_target = 0.0f;
        s               = p->dist;
        p->running      = 0;
    }

    p->theta_target = p->start_pos + p->dir * s;
    p->omega_target *= p->dir;
    p->alpha_target *= p->dir;
}

/* 通用斜坡：把 now 朝 cmd 推，一拍最多动 rate_max*dt */
float profile_slew(float cmd, float now, float rate_max, float dt)
{
    float step = rate_max * dt;
    float d    = cmd - now;

    if (rate_max <= 0.0f) return now;
    if (d >  step) return now + step;
    if (d < -step) return now - step;
    return cmd;
}

/* 终止轨迹：把参考点挪到“现在的位置”，切模式不会跳 */
void profile_stop(Profile_t *p)
{
    p->running       = 0;
    p->dist          = 0.0f;
    p->dir           = 1.0f;
    p->start_pos     = profile_get_pos();
    p->theta_target  = p->start_pos;
    p->omega_target  = 0.0f;
    p->alpha_target  = 0.0f;
    p->start_request = 0;
}
