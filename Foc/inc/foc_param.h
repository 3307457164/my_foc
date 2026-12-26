#ifndef __FOC_PARAM_H__
#define __FOC_PARAM_H__

#include "main.h"
#include "motor.h"
#include "board.h"

/* 常数*/
#define PI           3.141592653589793f
#define TWO_PI       (2.0f * PI)          // 或者直接写 6.283185307179586f
#define HALF_PI      (0.5f * PI)          // 顺手加上，反Park里经常用
#define SQRT3_OVER_2 0.8660254037844386f  // 二分之根号3
#define SQRT3        1.7320508075688772f  //根号3

/*PWM参数*/
#define PWM_FREQ_HZ   20000.0f             //PWM频率
#define PWM_PERIOD_S  (1.0f / PWM_FREQ_HZ) //周期
#define UVW_ARR       4249.0f              //PWM自动重装载值


#define OPENLOOP_VOLT 1.0f            //开环控制电压
#define OPENLOOP_STEP 0.003f          //开环控制每次步进弧度值

/* ---------------- 转子对齐(上电一次) ---------------- */
#define ALIGN_VOLT      3.0f                        /* 对齐电压*/
#define ALIGN_THETA     0.0f                        /* 对齐用的电角度 */
#define ALIGN_HOLD_MS   800u                        /* 保持时间(ms)，等转子稳住 */
#define ALIGN_SWING_ANGLE   HALF_PI
#define ALIGN_MOVE_MS       300U
#define ALIGN_END_HOLD_MS   100U

/* ---------------- 电流环(PI)参数 ---------------- */
#define CURRENT_LOOP_TS      (1.0f / 20000.0f)  /* 电流环周期(s) = 50us */
#define PID_KP_ID            4.71f   /*  Kp = L × ωc  Ki = R × ωc  ωc(目标带宽单位rad/s) 零极点对消*/
#define PID_KI_ID            31730.0f 
#define PID_KP_IQ            4.71f 
#define PID_KI_IQ            31730.0f    

/* ---------------- 速度环(PI)参数 ---------------- */
/*Kp_speed = (2π/60) × J × ω_s / Kt     // 单位 A/rpm
Ki_speed = Kp_speed × (ω_s / 3)       // 单位 A/(rpm·s)
*/
#define SPEED_LOOP_DIV      40                                  /* 分频：每 40 个控制周期跑一次 = 2ms */
#define SPEED_LOOP_TS       (SPEED_LOOP_DIV * CURRENT_LOOP_TS)  /* 速度环周期 = 2ms */
#define PID_KP_SPEED        0.0004f                              /* 比例增益(A/rpm) */
#define PID_KI_SPEED        0.005f                               /* 积分增益 */
#define PID_OUT_MAX_SPEED   0.4f                                /* 速度环输出(iq给定)上限(A) */
#define PID_OUT_MIN_SPEED  (-0.4f)

/* ---------------- 位置环(P)参数 ---------------- */
/*f_p = f_s / 5        // 位置环带宽，初值取速度环带宽的 1/5Kp_pos = 60 × f_p    // 单位 rpm/rad，Ki = 0 */
#define POSITION_LOOP_DIV    80                                /* 每 80 个控制周期算一次 = 4ms，速度环的 1/2 速率 */
#define POSITION_LOOP_TS     (POSITION_LOOP_DIV * CURRENT_LOOP_TS)   /* 位置环周期 4ms */
#define PID_KP_POS          100.0f     /* rpm/rad */
#define PID_KI_POS          0.0f       /* 位置环不加积分 */
#define PID_KD_POS          0.0f       /* 不加微分，避免编码器量化噪声 */
#define PID_OUT_MAX_POS     100.0f     /* 位置环输出(转速给定)上限(rpm) */
#define PID_OUT_MIN_POS    (-100.0f)

/* ---------------- 死区补偿 ---------------- */
#define DEADTIME_COMP_VOLT     (VBUS_NOMINAL * DEADTIME_S / PWM_PERIOD_S) /* 12V×0.7us/50us=0.168V */
#define DEADTIME_CURRENT_FULL  0.02f   /* 满额补偿对应的参考电流(A)，先0.02，按实验调 */

/* ---------------- 速度规划(梯形) ---------------- */
#define PROFILE_VMAX_RPM     300.0f    /* 巡航速度上限(rpm) */
#define PROFILE_AMAX_RPM_S  3000.0f    /* 加速度上限(rpm/s)，0.1s 加到 300rpm */

/* ---------------- 有感/无感运行 ---------------- */
#define USE_ENCODER_DEFAULT        1u      /* 1 = 有感(编码器) ; 0 = 无感(观测器+PLL)，可在 STOP 下用 enc=0/1 切换 */
#define SENSORLESS_MIN_RPM         250.0f  /* 无感闭环可接手的最低转速(rpm) */
#define SENSORLESS_EMF_MIN         0.70f   /* 运行中 |ê| 低于此值判跌落(约130rpm) */
#define SENSORLESS_EMF_LOST_TICKS  1000u   /* 20kHz 连续50ms确认，躲开瞬时扰动 */


typedef enum
{
    FOC_MODE_STOP,
    FOC_MODE_OPENLOOP,
    FOC_MODE_SPEED,
    FOC_MODE_POSITION
}FocMode_t;

typedef struct 
{
    float vd;   //d轴(直轴)电压
    float vq;   //q轴(交轴)电压
    float theta;//电角度

    float valpha;//两相静止坐标系 α轴
    float vbeta; //两相静止坐标值 β轴

    float vu_raw;//未调制三相电压 
    float vv_raw;
    float vw_raw;

    float vu_mod;//svpwm零序注入后调制三相电压
    float vv_mod;
    float vw_mod;

    float duty_u;
    float duty_v;
    float duty_w;

    uint16_t ccr_u;
    uint16_t ccr_v;
    uint16_t ccr_w;

    float ialpha;   /* 实测电流 α 分量 */
    float ibeta;    /* 实测电流 β 分量 */
    float id;       /* 实测电流 d 分量 */
    float iq;       /* 实测电流 q 分量 */

    float id_target;   /* d轴电流给定(A) */
    float iq_target;   /* q轴电流给定(A)：速度/位置环输出 */
    float iq_ref;      /* q轴总给定 = iq_target + 齿槽前馈，限幅后送电流环和死区补偿 */

    FocMode_t mode;

    float rpm_target;   /* 速度环给定命令(rpm)：用户想去哪 */
    float rpm_ramp;     /* 速度模式：斜坡后的值，真正喂给速度环的目标 */
    float pos_target;   /* 位置环给定(机械角，度) */
}Foc_t;


#endif
