#include "foc_run.h"
#include "fault.h"

Foc_t g_foc;
Pid_t g_pid_id;
Pid_t g_pid_iq;
Pid_t g_pid_speed;
Pid_t g_pid_pos;

uint8_t g_use_encoder = USE_ENCODER_DEFAULT;   /* 1 = 有感(编码器) ; 0 = 无感(观测器+PLL) */

static uint16_t s_spd_div = 0;
static uint16_t s_pos_div = 0;
static float    s_ol_theta = 0.0f;   /* 开环：自己积分出来的电角度 */
static FocMode_t s_last_mode = FOC_MODE_STOP;   /* 上一拍的模式，用来检测进入沿 */

static void foc_output(void);
static void foc_current_loop(void);
float foc_get_speed_rpm(void);
static float foc_angle_get(void);
static void foc_speed_enter(void);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        encoder_update(&g_kth7823);
        current_sense_update(&g_current);

        /* 检查是否有故障，故障就停机直接返回 */
        fault_fast_update();
        if (fault_is_active())
        {
            foc_if_start_abort();
            motor_driver_disable();
            /* 撤销运动目标和电流目标，防止清除故障后自动重新启动 */
            g_foc.rpm_target = 0.0f;
            g_foc.iq_target  = 0.0f;
            g_foc.id_target  = 0.0f;
            /* 输出电压清零 */
            g_foc.vd = 0.0f;
            g_foc.vq = 0.0f;
            /* 清除 PID 积分，防止故障清除后带上故障前积累的输出 */
            pid_reset(&g_pid_speed);
            pid_reset(&g_pid_pos);
            pid_reset(&g_pid_id);
            pid_reset(&g_pid_iq);
            return;
        }

        /* 模式切换沿：进入速度模式时决定要不要走 IF 启动，离开则取消 */
        if (g_foc.mode != s_last_mode)
        {
            if (g_foc.mode == FOC_MODE_SPEED) foc_speed_enter();
            else foc_if_start_abort();
            s_last_mode = g_foc.mode;
        }

        /* 无感起步：IF 强拖中，角度和电流给定都由启动策略接管，速度环暂停 */
        if (g_if_start.active)
        {
            float emf = sqrtf(g_emf_obs.e_hat_alpha * g_emf_obs.e_hat_alpha
                            + g_emf_obs.e_hat_beta  * g_emf_obs.e_hat_beta);
            uint8_t rst = foc_if_start_update(emf, g_pll.theta, g_pll.locked);

            g_foc.id_target = g_if_start.id_a;
            g_foc.iq_target = g_if_start.iq_a;

            if (rst == IF_START_READY)
            {
                /* 交接给速度环：mode 不变(仍是 SPEED)，预置积分防掉速 */
                float dir = (g_if_start.dir > 0) ? 1.0f : -1.0f;
                g_foc.rpm_ramp         = g_if_start.rpm;
                g_pid_speed.error_last = 0.0f;
                g_pid_speed.integral   = dir * IF_START_SWITCH_IQ / PID_KI_SPEED;
                g_pid_speed.output     = dir * IF_START_SWITCH_IQ;
                foc_if_start_abort();
            }
            else if (rst == IF_START_FAILED)
            {
                /* 启动超时：撤力回 STOP，等重新下命令 */
                g_foc.mode       = FOC_MODE_STOP;
                g_foc.rpm_target = 0.0f;
                g_foc.iq_target  = 0.0f;
                g_foc.id_target  = 0.0f;
                g_foc.rpm_ramp   = 0.0f;
                g_foc.vd         = 0.0f;
                g_foc.vq         = 0.0f;
                pid_reset(&g_pid_speed);
                pid_reset(&g_pid_pos);
                pid_reset(&g_pid_id);
                pid_reset(&g_pid_iq);
                foc_if_start_abort();
                motor_driver_disable();
                s_last_mode = FOC_MODE_STOP;
                return;
            }
        }

        /* 这一拍的电角度 */
        g_foc.theta = foc_angle_get();

        switch (g_foc.mode)
        {
            case FOC_MODE_OPENLOOP:
                s_ol_theta += OPENLOOP_STEP;
                if (s_ol_theta >= TWO_PI) s_ol_theta -= TWO_PI;
                g_foc.theta = s_ol_theta;
                break;
            case FOC_MODE_SPEED:
                if ((!g_if_start.active) && (++s_spd_div >= SPEED_LOOP_DIV))
                {
                    s_spd_div = 0;
                    fault_slow_update();
                    /* 速度给定按加速度上限斜坡推进，不再阶跃 */
                    g_foc.rpm_ramp = profile_slew(g_foc.rpm_target, g_foc.rpm_ramp,PROFILE_AMAX_RPM_S, SPEED_LOOP_TS);
                    g_pid_speed.target   = g_foc.rpm_ramp;
                    g_pid_speed.feedback = foc_get_speed_rpm();
                    pid_update(&g_pid_speed);
                    g_foc.iq_target = g_pid_speed.output;
                }
                break;
            case FOC_MODE_POSITION:
                ++s_pos_div;
                if (s_pos_div >= POSITION_LOOP_DIV)   /* 第 80 拍 = 4ms：规划 + 位置环 + 速度环 */
                {
                    s_pos_div = 0;
                    /* 1) 新请求：起点取当前实际位置(多圈rad)，再启动轨迹 */
                    if (g_profile.start_request)
                    {
                        g_profile.start_request = 0;
                        profile_start(&g_profile, profile_get_pos(), g_profile.start_delta);
                    }
                    /* 2) 轨迹推一拍 4ms */
                    profile_update(&g_profile, POSITION_LOOP_TS);
                    /* 3) 位置环跟踪规划位置(多圈rad) */
                    g_pid_pos.target   = g_profile.theta_target;
                    g_pid_pos.feedback = profile_get_pos();
                    pid_update(&g_pid_pos);
                    /* 4) 速度给定 = 规划速度前馈 + 位置环修正，单位 rpm */
                    g_foc.rpm_ramp = g_profile.omega_target * 60.0f / TWO_PI + g_pid_pos.output;
                    /* 5) 同一拍立刻跑速度环，用上新的给定 */
                    g_pid_speed.target   = g_foc.rpm_ramp;
                    g_pid_speed.feedback = encoder_get_speed_rpm(&g_kth7823);
                    pid_update(&g_pid_speed);
                    g_foc.iq_target = g_pid_speed.output;
                }
                else if (s_pos_div == SPEED_LOOP_DIV)  /* 第 40 拍 = 2ms：只跑速度环 */
                {
                    fault_slow_update();
                    g_pid_speed.target   = g_foc.rpm_ramp;
                    g_pid_speed.feedback = encoder_get_speed_rpm(&g_kth7823);
                    pid_update(&g_pid_speed);
                    g_foc.iq_target = g_pid_speed.output;
                }
                break;
            case FOC_MODE_STOP:
                /* 停机：不输出电压，也不跑观测器/PLL/电流环(占空比已由驱动关断)。
                   直接返回把 20kHz 中断压到最短，避免把主循环(SysTick/串口)饿死 */
                g_foc.iq_ref = 0.0f;
                g_foc.vd = 0.0f;
                g_foc.vq = 0.0f;
                return;
            default:
                break;
        }

        foc_current_loop();//电流环
        foc_output();//输出三相PWM占空比
    }
}

/* 当前实际转速(rpm)：有感用编码器，无感用 PLL 转速 */
float foc_get_speed_rpm(void)
{
    if (g_use_encoder) return encoder_get_speed_rpm(&g_kth7823);
    return g_pll.omega_filt * 60.0f / (TWO_PI * (float)MOTOR_POLE_PAIRS);
}

/* 这一拍的电角度来源：IF 强拖 > 编码器 > PLL */
static float foc_angle_get(void)
{
    if (g_if_start.active) return g_if_start.theta;
    if (g_use_encoder)     return encoder_get_elec_angle(&g_kth7823);
    return g_pll.theta;
}

/* 进入速度模式那一拍调用：无感静止起步先走 IF 强拖，其余直接闭环 */
static void foc_speed_enter(void)
{
    foc_if_start_abort();

    if (g_use_encoder) return;   /* 有感直接闭环，不用强拖 */

    /* 已经在转且 PLL 锁定：直接接手闭环，不用强拖 */
    if (g_pll.locked && (fabsf(foc_get_speed_rpm()) >= SENSORLESS_MIN_RPM)) return;

    g_foc.rpm_ramp = 0.0f;
    pid_reset(&g_pid_speed);
    pid_reset(&g_pid_iq);
    pid_reset(&g_pid_id);
    foc_if_start_begin((g_foc.rpm_target >= 0.0f) ? 1 : -1);
}

/* ---------- 三相占空比输出给UVW---------- */
static void foc_output(void)
{
    inv_park(&g_foc);
    inv_clarke(&g_foc);
    /* 无感影子运行：观测器 + PLL 每拍并行计算，控制仍用编码器角度 */
    emf_obs_update(&g_emf_obs, g_foc.valpha, g_foc.vbeta, g_foc.ialpha, g_foc.ibeta);
    pll_update(&g_pll, g_emf_obs.e_hat_alpha, g_emf_obs.e_hat_beta);
    if(g_foc.mode == FOC_MODE_SPEED || g_foc.mode == FOC_MODE_POSITION) deadtime_compensate(&g_foc);   /* 在 SVPWM 零序注入之前加 */
    svpwm_calc(&g_foc, g_current.vbus);
    motor_drive_pwm_update(&g_foc);
}

/* ---------- 电流内环：所有模式共用 ---------- */
static void foc_current_loop(void)
{
    clarke(&g_foc, g_current.iu, g_current.iv, g_current.iw);
    park(&g_foc);

    /* 停机：不输出电压，清零给定和 PI 输出，避免积分器对着零漂空转到 2~7V */
    if (g_foc.mode == FOC_MODE_STOP)
    {
        g_foc.iq_ref = 0.0f;
        g_foc.vd = 0.0f;
        g_foc.vq = 0.0f;
        return;
    }

    /* 开环：电压硬给，PI 不参与；clarke/park 照跑，vofa 还能看 id/iq */
    if (g_foc.mode == FOC_MODE_OPENLOOP)
    {
        g_foc.vd = OPENLOOP_VOLT;
        g_foc.vq = 0.0f;
        return;
    }

    /* 交叉耦合 + 反电动势前馈：
       vd_ff = -ωe·Lq·iq
       vq_ff = Ke·ωm + ωe·Ld·id
       前馈先占住一部分电压圆，PI 只输出剩下的额度 */
    float vmax = (g_current.vbus > VBUS_MIN_RUN) ? (VOLT_LIMIT_SCALE * g_current.vbus / SQRT3)
                                                 : (VOLT_LIMIT_SCALE * VBUS_MIN_RUN / SQRT3);
    float vd_avail = vmax;
    float vq_avail = vmax;
    float vd_ff = 0.0f;
    float vq_ff = 0.0f;

    if ((g_foc.mode == FOC_MODE_SPEED || g_foc.mode == FOC_MODE_POSITION) && (!g_if_start.active))
    {
        float omega_m;
        float omega_e;

        if (g_use_encoder)
        {
            omega_m = encoder_get_mech_speed(&g_kth7823);
            omega_e = encoder_get_elec_speed(&g_kth7823);
        }
        else
        {
            omega_e = g_pll.omega_filt;
            omega_m = omega_e / (float)MOTOR_POLE_PAIRS;
        }

        vd_ff = -omega_e * MOTOR_LQ * g_foc.iq;
        vq_ff =  EMF_KE * omega_m + omega_e * MOTOR_LD * g_foc.id;

        vd_avail = vmax - fabsf(vd_ff);   if (vd_avail < 0.0f) vd_avail = 0.0f;
        vq_avail = vmax - fabsf(vq_ff);   if (vq_avail < 0.0f) vq_avail = 0.0f;
    }

    g_pid_id.out_max =  vd_avail;
    g_pid_id.out_min = -vd_avail;
    g_pid_iq.out_max =  vq_avail;
    g_pid_iq.out_min = -vq_avail;

    /* 齿槽前馈：按对齐后的机械角查表，只在有感闭环下生效 */
    float iq_ff = 0.0f;
    if ((g_foc.mode == FOC_MODE_SPEED || g_foc.mode == FOC_MODE_POSITION) && g_use_encoder)
    {
        iq_ff = foc_cogging_get(encoder_get_mech_angle_aligned(&g_kth7823));
    }
    /* q 轴总给定 = 外环输出 + 齿槽前馈，限幅后送电流环，死区补偿也用它 */
    g_foc.iq_ref = g_foc.iq_target + iq_ff;
    if (g_foc.iq_ref > COGGING_IQ_TOTAL_MAX) g_foc.iq_ref = COGGING_IQ_TOTAL_MAX;
    else if (g_foc.iq_ref < -COGGING_IQ_TOTAL_MAX) g_foc.iq_ref = -COGGING_IQ_TOTAL_MAX;
    g_pid_iq.target = g_foc.iq_ref;
    g_pid_iq.feedback = g_foc.iq;
    pid_update(&g_pid_iq);
    g_foc.vq = g_pid_iq.output + vq_ff;

    g_pid_id.target   = g_foc.id_target;
    g_pid_id.feedback = g_foc.id;
    pid_update(&g_pid_id);
    g_foc.vd = g_pid_id.output + vd_ff;

    /* 前馈加上后电压圆兜底，保证送进 SVPWM 的矢量一定在圆内 */
    float mag2 = g_foc.vd * g_foc.vd + g_foc.vq * g_foc.vq;
    if (mag2 > vmax * vmax)
    {
        float k = vmax / sqrtf(mag2);
        g_foc.vd *= k;
        g_foc.vq *= k;
    }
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
    g_foc.iq_ref = 0.0f;
    g_foc.rpm_target = 0.0f;
    g_foc.pos_target = 0.0f;
    g_foc.rpm_ramp = 0.0f;
    g_foc.mode = FOC_MODE_STOP;
}

static uint8_t foc_align_move(float target, uint16_t move_ms, uint16_t hold_ms)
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

        /* 中断还没开，故障检测要手动跑 */
        fault_fast_update();
        if (fault_is_active()) return 0u;

        HAL_Delay(1U);
    }
    return 1u;
}

uint8_t foc_align_rotor(void)
{
    uint8_t ok;

    current_sense_update(&g_current);
    g_current.vbus = g_current.vbus_raw;
    if (g_current.vbus < VBUS_MIN_RUN) return 0u;

    g_foc.theta = ALIGN_THETA;

    /* 0° → +90°，慢慢拉 */
    ok = foc_align_move(ALIGN_THETA + ALIGN_SWING_ANGLE,
                        ALIGN_MOVE_MS, ALIGN_END_HOLD_MS);

    /* +90° → -90°，慢慢拉到另一侧 */
    if (ok) ok = foc_align_move(ALIGN_THETA - ALIGN_SWING_ANGLE,
                                ALIGN_MOVE_MS * 2U, ALIGN_END_HOLD_MS);

    /* -90° → 0°，回到最终零点并稳定 */
    if (ok) ok = foc_align_move(ALIGN_THETA,
                                ALIGN_MOVE_MS, ALIGN_HOLD_MS);

    /* 趁电压还吸着、转子还贴着磁场，把这一刻记成电角度零点 */
    if (ok && !fault_is_active())
    {
        encoder_set_zero(&g_kth7823);
    }

    /* 撤力：零矢量，三相占空比都是 50%，不产生任何转矩 */
    g_foc.vd = 0.0f;
    g_foc.vq = 0.0f;
    foc_output();

    return (ok && !fault_is_active()) ? 1u : 0u;
}