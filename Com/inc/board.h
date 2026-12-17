#ifndef __BOARD_H
#define __BOARD_H

/* ========== 板级常量：板子决定的，你改不了只能查 ==========
 * 换板子 / 换器件才需要改这里。
 * 不 include 任何项目里的其它头文件。
 * ======================================================== */

/* ---- 母线 ---- */
#define VBUS_NOMINAL     12.0f             /* 标称母线电压(V) */
#define VBUS_SENSE_DIV   (4.7f / 104.7f)   /* R56/(R83+R56) */
#define VBUS_MIN_RUN     8.0f              /* 低于此值不允许驱动 */

/* ---- 电流采样电路 ---- */
#define CS_SHUNT_OHM     0.01f            /* 下桥采样电阻 10mΩ */
#define CS_AMP_GAIN      10.0f             /* 差分放大器增益 */

/* ---- ADC 芯片 ---- */
#define CS_ADC_VREF      3.3f
#define CS_ADC_FULL_SCALE 4096.0f          /* 12 位 */

/* ---- 功率级器件 ---- */
#define DEADTIME_S       0.7e-6          /* EG2104S 死区*/

#endif