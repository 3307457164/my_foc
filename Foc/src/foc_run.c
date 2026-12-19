#include "foc_run.h"

Foc_t g_foc;
Pid_t g_pid_id;
Pid_t g_pid_iq;
Pid_t g_pid_speed;
Pid_t g_pid_pos;

static uint16_t s_spd_div = 0;
static uint16_t s_pos_div = 0;
static float    s_ol_theta = 0.0f;   /* 开环：自己积分出来的电角度 */

//uint16_t test=0;

static void foc_output(void);
static void foc_current_loop(void);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        encoder_update(&g_kth7823);
        current_sense_update(&g_current);
        g_foc.theta = encoder_get_elec_angle(&g_kth7823);

        switch (g_foc.mode)
        {
            case FOC_MODE_OPENLOOP:
                s_ol_theta += OPENLOOP_STEP;
                if (s_ol_theta >= TWO_PI) s_ol_theta -= TWO_PI;
                g_foc.theta = s_ol_theta;
                break;
            case FOC_MODE_SPEED:
                if (++s_spd_div >= SPEED_LOOP_DIV)
                {
                    s_spd_div = 0;
                    g_pid_speed.target   = g_foc.rpm_target;
                    g_pid_speed.feedback = encoder_get_speed_rpm(&g_kth7823);
                    pid_update(&g_pid_speed);
                    g_foc.iq_target = g_pid_speed.output;
                }
                break;
            case FOC_MODE_POSITION:
                ++s_pos_div;
                /* 速度环：第 40 拍、第 80 拍各跑一次，间隔 2ms */
                if (s_pos_div == SPEED_LOOP_DIV || s_pos_div == POSITION_LOOP_DIV)
                {
                    g_pid_speed.target   = g_foc.rpm_target;
                    g_pid_speed.feedback = encoder_get_speed_rpm(&g_kth7823);
                    pid_update(&g_pid_speed);
                    g_foc.iq_target = g_pid_speed.output;
                }
                /* 位置环：第 80 拍跑一次，跑完清零重新数 */
                if (s_pos_div == POSITION_LOOP_DIV)
                {
                    s_pos_div = 0;
                    g_pid_pos.target   = g_foc.pos_target * (PI / 180.0f);   /* 度 -> rad */
                    g_pid_pos.feedback = encoder_get_mech_angle_total(&g_kth7823);
                    pid_update(&g_pid_pos);
                    g_foc.rpm_target = g_pid_pos.output;
                }
                break;
            case FOC_MODE_STOP:
                break;
            default:
                break;
        }

        foc_current_loop();//电流环
        foc_output();//输出三相PWM占空比
        foc_cogging_isr_tick();   /* 齿槽标定扫描用，没在标定时立刻返回 */
    }
}

/* 电压圆限幅：|v| 超过 vlim 就按比例缩到圆上。
   Clarke 是幅值不变型，线性 SVPWM 能输出的最大电压矢量幅值 = vbus/√3。
   用实测 vbus，母线电压下降时上限也跟着降。 */
static void voltage_circle_limit(Foc_t *foc, float vbus)
{
    float vlim  = VOLT_LIMIT_SCALE * vbus / SQRT3;
    float vmag2 = foc->vd * foc->vd + foc->vq * foc->vq;

    if (vmag2 <= vlim * vlim) return;      /* 没超圆直接返回，不浪费 sqrt */

    float vmag = sqrtf(vmag2);
    float k    = vlim / vmag;

    /* 把被削掉的电压从电流环积分里退回去，防止积分继续顶 */
    if (g_pid_id.ki > 0.0f)
        g_pid_id.integral -= foc->vd * (1.0f - k) / g_pid_id.ki;
    if (g_pid_iq.ki > 0.0f)
        g_pid_iq.integral -= foc->vq * (1.0f - k) / g_pid_iq.ki;

    foc->vd *= k;
    foc->vq *= k;
}


/* ---------- 三相占空比输出给UVW---------- */
static void foc_output(void)
{
    voltage_circle_limit(&g_foc, g_current.vbus);   /* 必须在 inv_park 之前 */
    inv_park(&g_foc);
    inv_clarke(&g_foc);
    if(g_foc.mode == FOC_MODE_SPEED || g_foc.mode == FOC_MODE_POSITION) deadtime_compensate(&g_foc);   /* 在 SVPWM 零序注入之前加 */
    svpwm_calc(&g_foc, g_current.vbus);
    motor_drive_pwm_update(&g_foc);
}

/* ---------- 电流内环：所有模式共用 ---------- */
static void foc_current_loop(void)
{
    clarke(&g_foc, g_current.iu, g_current.iv, g_current.iw);
    park(&g_foc);

    /* 开环：电压硬给，PI 不参与；clarke/park 照跑，vofa 还能看 id/iq */
    if (g_foc.mode == FOC_MODE_OPENLOOP)
    {
        g_foc.vd = OPENLOOP_VOLT;
        g_foc.vq = 0.0f;
        g_foc.iq_ff = 0.0f;
        g_foc.iq_ref = 0.0f;
        return;
    }

    /* 齿槽前馈：按对齐后的机械角查表，叠加到 iq 给定 */
    g_foc.iq_ff = 0.0f;
    if (foc_cogging_is_enabled() &&
        (g_foc.mode == FOC_MODE_SPEED || g_foc.mode == FOC_MODE_POSITION))
    {
        g_foc.iq_ff = foc_cogging_get(encoder_get_mech_angle_aligned(&g_kth7823));
    }

    g_foc.iq_ref = g_foc.iq_target + g_foc.iq_ff;
    if (g_foc.iq_ref > COGGING_IQ_TOTAL_MAX)
    {
        g_foc.iq_ref = COGGING_IQ_TOTAL_MAX;
    }
    else if (g_foc.iq_ref < -COGGING_IQ_TOTAL_MAX)
    {
        g_foc.iq_ref = -COGGING_IQ_TOTAL_MAX;
    }

    g_pid_id.target   = g_foc.id_target;
    g_pid_id.feedback = g_foc.id;
    pid_update(&g_pid_id);
    g_foc.vd = g_pid_id.output;

    g_pid_iq.target   = g_foc.iq_ref;
    g_pid_iq.feedback = g_foc.iq;
    pid_update(&g_pid_iq);
    g_foc.vq = g_pid_iq.output;
}

void foc_run_init(void)
{
    pid_init(&g_pid_id, PID_KP_ID, PID_KI_ID, 0.0f, CURRENT_LOOP_TS, -(VBUS_NOMINAL / SQRT3), VBUS_NOMINAL / SQRT3);
    pid_init(&g_pid_iq, PID_KP_IQ, PID_KI_IQ, 0.0f, CURRENT_LOOP_TS, -(VBUS_NOMINAL / SQRT3), VBUS_NOMINAL / SQRT3);
    pid_init(&g_pid_speed,PID_KP_SPEED,PID_KI_SPEED,0.0f,SPEED_LOOP_TS,PID_OUT_MIN_SPEED,PID_OUT_MAX_SPEED);
    pid_init(&g_pid_pos, PID_KP_POS, PID_KI_POS, PID_KD_POS, POSITION_LOOP_TS, PID_OUT_MIN_POS, PID_OUT_MAX_POS);
    g_foc.vd = 0.0f;
    g_foc.vq = 0.0f;
    g_foc.theta = 0.0f;
    g_foc.id_target = 0.0f;
    g_foc.iq_target = 0.0f;
    g_foc.iq_ff = 0.0f;
    g_foc.iq_ref = 0.0f;
    g_foc.rpm_target = 0.0f;
    g_foc.pos_target = 0.0f;
    g_foc.mode = FOC_MODE_STOP;
}

static void foc_align_move(float target, uint16_t move_ms, uint16_t hold_ms)
{
    float start = g_foc.theta;
    uint32_t total = (uint32_t)move_ms + hold_ms;
    uint32_t t;

    for (t = 0U; t < total; t++)
    {
        if (t < move_ms)
        {
            float k = (float)t / (float)(move_ms - 1U);
            k = k * k * (3.0f - 2.0f * k);   /* 慢起慢停 */
            g_foc.theta = start + (target - start) * k;
        }
        else
        {
            g_foc.theta = target;
        }

        g_foc.vd = ALIGN_VOLT;
        g_foc.vq = 0.0f;
        foc_output();

        encoder_update(&g_kth7823);
        current_sense_update(&g_current);
        HAL_Delay(1U);
    }
}

uint8_t foc_align_rotor(void)
{
    current_sense_update(&g_current);
    g_current.vbus = g_current.vbus_raw;
    if (g_current.vbus < VBUS_MIN_RUN) return 0u;

    g_foc.theta = ALIGN_THETA;

    /* 0° → +90°，慢慢拉 */
    foc_align_move(ALIGN_THETA + ALIGN_SWING_ANGLE,
                   ALIGN_MOVE_MS, ALIGN_END_HOLD_MS);

    /* +90° → -90°，慢慢拉到另一侧 */
    foc_align_move(ALIGN_THETA - ALIGN_SWING_ANGLE,
                   ALIGN_MOVE_MS * 2U, ALIGN_END_HOLD_MS);

    /* -90° → 0°，回到最终零点并稳定 */
    foc_align_move(ALIGN_THETA,
                   ALIGN_MOVE_MS, ALIGN_HOLD_MS);

    encoder_set_zero(&g_kth7823);

    g_foc.vd = 0.0f;
    g_foc.vq = 0.0f;
    foc_output();

    return 1u;
}