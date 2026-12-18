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
    if (htim->Instance == TIM6)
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
    }
}

/* ---------- 三相占空比输出给UVW---------- */
static void foc_output(void)
{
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
        return;
    }

    g_pid_id.target   = g_foc.id_target;
    g_pid_id.feedback = g_foc.id;
    pid_update(&g_pid_id);
    g_foc.vd = g_pid_id.output;

    g_pid_iq.target   = g_foc.iq_target;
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
}

/**
 * @brief 一次性转子对齐：把转子拉到电角度 0，并把这一刻记成编码器零点
 * @return 1 = 对齐成功  0 = 母线太低，没做，零点不可信
 * @note  必须在 TIM6 控制中断启动之前调用。
 *        中断里有自己的 switch，会把 vd/vq 和 CCR 改掉，两边会打架。
 */
uint8_t foc_align_rotor(void)
{
    uint16_t t;

    /* 母线滤波爬得慢(α=0.05, τ≈1ms)，先读一次原始值直接跳过去，免得占空比算错 */
    current_sense_update(&g_current);
    g_current.vbus = g_current.vbus_raw;

    if (g_current.vbus < VBUS_MIN_RUN) return 0u;

    /* --- 1) 给一个固定不动的电压矢量：theta = 0，电压全给 d 轴 --- */
    g_foc.theta = ALIGN_THETA;
    g_foc.vd    = ALIGN_VOLT;
    g_foc.vq    = 0.0f;

    inv_park(&g_foc);       /* vd/vq -> vα/vβ */
    inv_clarke(&g_foc);     /* vα/vβ -> vu/vv/vw */
    svpwm_calc(&g_foc, g_current.vbus);
    motor_drive_pwm_update(&g_foc);

    /* --- 2) 保持住：矢量不动，转子顺着磁拉力转到这个方向 --- */
    for (t = 0u; t < ALIGN_HOLD_MS; t++)
    {
        encoder_update(&g_kth7823);     /* 读 TIM3 计数，更新角度与速度 */
        current_sense_update(&g_current);
        HAL_Delay(1u);
    }

    /* --- 3) 趁电压还吸着、转子还贴着磁场，把这一刻记成电角度零点 ---
       (撤力后再记会被齿槽力往回拽一点，记下来的就不是对齐位置了) */
    encoder_set_zero(&g_kth7823);

    /* --- 4) 撤力：零矢量，三相占空比都是 50%，不产生任何转矩 --- */
    g_foc.vd = 0.0f;
    g_foc.vq = 0.0f;
    inv_park(&g_foc);
    inv_clarke(&g_foc);
    svpwm_calc(&g_foc, g_current.vbus);
    motor_drive_pwm_update(&g_foc);

    return 1u;
}