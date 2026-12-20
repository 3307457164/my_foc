#ifndef __FOC_COGGING_H__
#define __FOC_COGGING_H__

#include "foc_param.h"

#define COGGING_LUT_SIZE          720U      /* 360° / 0.5° = 720 个点 */
#define COGGING_LUT_MAX_IQ        0.12f     /* 单点前馈电流限幅(A) */
#define COGGING_IQ_TOTAL_MAX      0.50f     /* iq_ref 总限幅(A) */

/* 齿槽保持电流前馈表：720 点，每格 0.5° 机械角，单位 A，已固化在 Flash。
 * 索引基准是"对齐后的机械角"[0, 2π)：每次上电必须先执行 foc_align_rotor()
 * 完成对齐，再使能前馈，否则表的相位会错。 */
extern const float g_cogging_lut[COGGING_LUT_SIZE];

/* 查表：传入对齐后的机械角(rad)，返回补偿电流(A)，相邻点线性插值 */
float foc_cogging_get(float mech_angle_aligned);

#endif
