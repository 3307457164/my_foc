#ifndef __FOC_IF_START_H__
#define __FOC_IF_START_H__

#include "foc_param.h"

/* ================= I/F 强拖启动策略 =================
   电流环闭环(I)，角度/频率开环(F)。
   只在无感速度模式起步时生效，是速度模式内部的启动阶段，不是独立模式。 */
#define IF_START_IQ_A          0.35f   /* 强拖电流(A)：12V 下 0.35A@300rpm 约 5.1V，留电压圆余量 */
#define IF_START_IQ_BREAK      0.50f   /* 起步冲击电流(A)：专治低速粘滞，R*0.5=5.05V */
#define IF_START_BREAK_MS      600u    /* 冲击段持续时间(ms) */
#define IF_START_RAMP_RPM_S    200.0f  /* 加速斜率(rpm/s) */
#define IF_START_SWITCH_RPM    300.0f  /* 拖到这个转速准备切闭环 */
#define IF_START_SWITCH_EMF    0.55f   /* 允许切换的最小 |ê|(V)，约 102rpm */
#define IF_START_SWITCH_ANGLE  55.0f   /* 允许切换的最大角度差(度) */
#define IF_START_SWITCH_IQ     0.40f   /* 切换瞬间速度环的初始电流(A) */
#define IF_START_TIMEOUT_MS    6000u   /* 启动超时(ms) */

/* foc_if_start_update() 的返回值 */
#define IF_START_RUNNING   0u
#define IF_START_READY     1u
#define IF_START_FAILED    2u

typedef struct
{
    uint8_t  active;     /* 1 = 正在强拖：角度和电流给定由它接管 */
    int8_t   dir;        /* 强拖方向 +1 / -1 */
    float    rpm;        /* 当前强拖转速(rpm，带符号) */
    float    theta;      /* 当前强拖电角度(rad, 0~2π) */
    float    emf;        /* 最近一次 |ê|(V)，调试用 */
    float    angle_err;  /* 强制角度与观测角度之差(rad)，调试用 */
    float    id_a;       /* 这一拍该给的 d 轴电流(A) */
    float    iq_a;       /* 这一拍该给的 q 轴电流(A) */
    uint32_t tick;       /* 已过拍数(50us/拍) */
} IfStart_t;

extern IfStart_t g_if_start;

void    foc_if_start_begin(int8_t dir);
void    foc_if_start_abort(void);
uint8_t foc_if_start_is_active(void);
uint8_t foc_if_start_update(float emf, float pll_theta, uint8_t pll_locked);

#endif
