#include "fault.h"
#include "current_sense.h"
#include "foc_run.h"
#include "encoder.h"
#include <math.h>

static uint32_t s_fault_latched = FAULT_NONE;//故障状态锁存变量

static uint16_t s_uv_count = 0;//欠压时间计数
static uint16_t s_ov_count = 0;//过压时间计数
static uint16_t s_stall_count = 0;//堵转时间计数
static uint16_t s_oc_count    = 0;//过流时间计数
static uint16_t s_emf_lost_cnt = 0;//反电动势跌落计数

/// @brief 置位故障模式位
/// @param fault_code 故障码值
static void fault_set(uint32_t fault_code)
{
    s_fault_latched |= fault_code;
}

/// @brief 初始化
/// @param  NONE
void fault_init(void)
{
    s_fault_latched = FAULT_NONE;
    s_ov_count = 0;
    s_uv_count = 0;
    s_stall_count = 0;
    s_emf_lost_cnt = 0;
}

/// @brief 检查是否过压欠压
/// @param  NONE
static void fault_check_vbus(void)
{
    float vbus = g_current.vbus_raw;

    if (vbus < VBUS_UV_TRIP)
    {
        if (s_uv_count < 65535u) s_uv_count++;
    }
    else
    {
        s_uv_count = 0;
    }

    if (vbus > VBUS_OV_TRIP)
    {
        if (s_ov_count < 65535u) s_ov_count++;
    }
    else
    {
        s_ov_count = 0;
    }

    if (s_uv_count >= VBUS_UV_CONFIRM_CNT) fault_set(FAULT_UV);
    if (s_ov_count >= VBUS_OV_CONFIRM_CNT) fault_set(FAULT_OV);
}

/// @brief 检查是否堵转
/// @param  NONE
static void fault_check_stall(void)
{
    float rpm_target_abs;
    float rpm_truth_abs;
    float iq_abs;
    float rpm_fb_trip;

    /* 第一版只在速度模式下检测堵转 */
    if (g_foc.mode != FOC_MODE_SPEED)
    {
        s_stall_count = 0;
        return;
    }
    /* 获取目标转速、实际转速和q轴电流的绝对值 */
    rpm_target_abs = fabsf(g_foc.rpm_ramp);
    rpm_truth_abs  = fabsf(foc_get_speed_rpm());
    iq_abs         = fabsf(g_foc.iq);

    /* 根据目标转速动态计算堵转转速阈值 */
    rpm_fb_trip = rpm_target_abs * STALL_RPM_RATIO;

    /* 防止低速时阈值太小，受编码器噪声影响 阈值低于10就直接改为10*/
    if (rpm_fb_trip < STALL_RPM_FB_FLOOR) rpm_fb_trip = STALL_RPM_FB_FLOOR;
    /*
     * 同时满足以下条件：
     * 1. 目标转速高于最低检测转速
     * 2. 实际转速远低于目标转速的某百分比
     * 3. 实际q轴电流持续较大
     */
    if ((rpm_target_abs > STALL_RPM_CMD_MIN) && (rpm_truth_abs < rpm_fb_trip) && (iq_abs > STALL_IQ_MIN))
    {
        if (s_stall_count < 65535u) s_stall_count++;
    }
    else
    {
        s_stall_count = 0;
    }
    /* 连续满足约300ms后锁存堵转故障 */
    if (s_stall_count >= STALL_CONFIRM_CNT) fault_set(FAULT_STALL);
}

/**
 * @brief 无感运行跌落检测：反电动势消失 → 失步/堵转/掉电
 * @param  NONE
 */
static void fault_check_emf_lost(void)
{
    float emf2;

    /* 只在无感速度闭环时监控；IF 强拖阶段反电动势还没起来，不判 */
    if (g_use_encoder || (g_foc.mode != FOC_MODE_SPEED) || foc_if_start_is_active())
    {
        s_emf_lost_cnt = 0;
        return;
    }

    /* 用平方比较，省一次 sqrtf（20kHz 每拍都跑） */
    emf2 = g_emf_obs.e_hat_alpha * g_emf_obs.e_hat_alpha
         + g_emf_obs.e_hat_beta  * g_emf_obs.e_hat_beta;

    if (emf2 < (SENSORLESS_EMF_MIN * SENSORLESS_EMF_MIN))
    {
        if (s_emf_lost_cnt < 65535u) s_emf_lost_cnt++;
        if (s_emf_lost_cnt >= SENSORLESS_EMF_LOST_TICKS)
        {
            fault_set(FAULT_EMF_LOST);
        }
    }
    else
    {
        s_emf_lost_cnt = 0;
    }
}

/**
 * @brief 检查过流
 * @param  NONE
 */
static void fault_check_overcurrent(void)
{
    float iu_abs = fabsf(g_current.iu);
    float iv_abs = fabsf(g_current.iv);
    float iw_abs = fabsf(g_current.iw);

    if((iu_abs>OC_TRIP_CURRENT)||(iv_abs>OC_TRIP_CURRENT)||(iw_abs>OC_TRIP_CURRENT))
    {
        if(s_oc_count<65535) s_oc_count++;
    }
    else s_oc_count = 0;

    if (s_oc_count >= OC_CONFIRM_CNT) fault_set(FAULT_OC);
}

/// @brief 需要高速检测的故障
/// @param NONE
void fault_fast_update(void)
{
    fault_check_vbus();
    fault_check_overcurrent();
    fault_check_emf_lost();
}

/// @brief 慢速检测故障
/// @param  NONE
void fault_slow_update(void)
{
    fault_check_stall();
}

/// @brief 获取故障状态:当前处于哪个故障
/// @param  NONE
/// @return 故障值
uint32_t fault_get_state(void)
{
    return s_fault_latched;
}

/// @brief 当前是否有故障
/// @param  NONE
/// @return 1: 故障  0:没有故障
uint8_t fault_is_active(void)
{
    return (s_fault_latched != FAULT_NONE) ? 1:0;
}

/// @brief 是否可以清除故障状态
/// @param  NONE
/// @return 1:可以清除 0:不能清除(还在故障条件内)
uint8_t fault_can_clear(void)
{
    if ((s_fault_latched & FAULT_UV) && (g_current.vbus_raw < VBUS_UV_RECOVER)) return 0;
    if ((s_fault_latched & FAULT_OV) && (g_current.vbus_raw > VBUS_OV_RECOVER)) return 0;
    if (s_fault_latched & FAULT_STALL)
    {
        /* 1. 运动命令必须已经撤销 */
        if (g_foc.rpm_target != 0.0f) return 0;
        /* 2. 实际转速必须基本停下，不能只看命令 */
        if (fabsf(encoder_get_speed_rpm(&g_kth7823)) > STALL_RECOVER_SPEED_RPM_MAX) return 0;
        /* 3. 实际相电流必须已经衰减 */
        if ((fabsf(g_current.iu) > STALL_RECOVER_CURRENT_MAX) ||
            (fabsf(g_current.iv) > STALL_RECOVER_CURRENT_MAX) ||
            (fabsf(g_current.iw) > STALL_RECOVER_CURRENT_MAX))
        {
            return 0;
        }
    }
    if (s_fault_latched & FAULT_OC)
    {
        /* 三相电流必须都掉下来，否则一清就立刻再跳 */
        if ((fabsf(g_current.iu) > OC_RECOVER_CURRENT) ||
            (fabsf(g_current.iv) > OC_RECOVER_CURRENT) ||
            (fabsf(g_current.iw) > OC_RECOVER_CURRENT))
        {
            return 0;
        }
    }
    return 1;
}

/**
 * @brief 能否重新使能工作
 * @param  NONE
 * @return 0:否 1:可以使能
 */
uint8_t fault_can_enable(void)
{
    if (fault_is_active()) return 0;                      /* 还有锁存故障 */
    if (g_current.vbus_raw < VBUS_UV_RECOVER) return 0;   /* 母线没回到正常区 */
    if (g_current.vbus_raw > VBUS_OV_RECOVER) return 0;
    return 1;
}

/// @brief 清除故障状态变量改为NONE
/// @param  NONE
void fault_clear(void)
{
    if (fault_can_clear())
    {
        s_fault_latched = FAULT_NONE;
        s_ov_count = 0;
        s_uv_count = 0;
        s_stall_count = 0;
        s_oc_count = 0;
        s_emf_lost_cnt = 0;
    }
}
