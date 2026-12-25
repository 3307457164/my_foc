#ifndef __FAULT_H__
#define __FAULT_H__

#include "main.h"

/* ---------------- 故障位定义 ---------------- */
#define FAULT_NONE        0u
#define FAULT_UV          (1u << 0)   /* 母线欠压 */
#define FAULT_OV          (1u << 1)   /* 母线过压 */
#define FAULT_STALL       (1u << 2)   /* 电机堵转 */
#define FAULT_OVER_TEMP   (1u << 3)   /* 过温，预留 */
#define FAULT_OC          (1u << 4)   /* 软件过流：相电流超阈值 */
#define FAULT_EMF_LOST    (1u << 5)   /* 无感运行中反电动势跌落（失步/堵转/掉电） */

/* 母线保护阈值：
欠压:10V
欠压恢复:11.5V
过压:14.5V
过压恢复:13.5V
*/
#define VBUS_UV_TRIP       10.0f
#define VBUS_UV_RECOVER    11.5f
#define VBUS_OV_TRIP       14.5f
#define VBUS_OV_RECOVER    13.5f
/* 20kHz下：10次=0.5ms，20次=1ms */
#define VBUS_OV_CONFIRM_CNT  10U
#define VBUS_UV_CONFIRM_CNT  20U

/* ---------------- 堵转保护策略 ---------------- */
#define STALL_RPM_CMD_MIN    20.0f   /* 目标转速绝对值高于20rpm才启用堵转检测 */
#define STALL_RPM_RATIO      0.25f   /* 实际转速低于目标转速的25% */
#define STALL_RPM_FB_FLOOR   10.0f   /* 低速堵转最低判断阈值，防止阈值受编码器噪声影响 */
#define STALL_IQ_MIN         0.3f    /* 实际q轴电流绝对值高于此值才判堵转(本工程速度环输出限幅0.4A) */
#define STALL_CONFIRM_CNT    150U    /* 2ms调用一次，约300ms确认堵转 */
/* ---------------- 堵转恢复条件 ---------------- */
#define STALL_RECOVER_SPEED_RPM_MAX 10.0f  /* 清除堵转前，实际转速必须低于10rpm */
#define STALL_RECOVER_CURRENT_MAX  0.1f  /* 清除堵转前，实际相电流必须低于0.1A */

/* ---------------- 软件过流保护 ----------------
 * 20kHz 调用 => 每 50µs 判一次
 * 阈值 2.5A：正常最大 iq 给定只有 0.4A，余量足够；
 * 50mΩ×10 后量程约 ±3.3A(偏置 1.65V)，3A 贴着运放饱和边，降到 2.5A 留出检测余量
 */
#define OC_TRIP_CURRENT      2.5f   /* 任一相 |i| 超过 2.5A 判过流 */
#define OC_CONFIRM_CNT       2     /* 连续 2 次(100µs)确认，躲开单次采样毛刺 */
#define OC_RECOVER_CURRENT   0.5f   /* 清除故障前三相电流都要低于 0.5A */

void fault_init(void);
void fault_fast_update(void);
void fault_slow_update(void);
uint32_t fault_get_state(void);
uint8_t fault_is_active(void);
uint8_t fault_can_clear(void);
uint8_t fault_can_enable(void);
void fault_clear(void);

#endif
