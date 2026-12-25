#ifndef __CURRENT_SENSE_H__
#define __CURRENT_SENSE_H__

#include "main.h"
#include "board.h"
#include "tim.h"
#include "foc_param.h"

#define MOTOR_SAMPLE_OFFSET 150U
#define MOTOR_SAMPLE_CCR    ((uint32_t)(UVW_ARR) - MOTOR_SAMPLE_OFFSET)

/*3.3V / 4096 = 0.806mV  ← 一个计数代表多少伏
  0.05Ω × 10 = 0.5V/A  ← 1安培在运放输出端产生多少伏
  0.806mV / 0.5V/A = 1.61mA ← 一个计数代表多少安培*/
#define CS_AMP_PER_COUNT (CS_ADC_VREF / CS_ADC_FULL_SCALE / (CS_SHUNT_OHM * CS_AMP_GAIN))
#define CS_VBUS_PER_COUNT (CS_ADC_VREF/CS_ADC_FULL_SCALE/VBUS_SENSE_DIV )/*ADC采集一个数代表母线多少真实电压*/

#define CS_CALIB_SAMPLES  1000    /*零偏标定的采样点数(采集多少次)*/
#define CS_CALIB_INTERVAL 1       /*两次采样间隔(间隔多长时间采集一次)*/

#define CS_SIGN_IU        (1.0f)  /*U相电流方向修正(+1/-1)*/
#define CS_SIGN_IW        (1.0f)  /*W相电流方向修正(+1/-1)*/

/* raw[]的下标:哪一路对应哪一相,避免代码里出现魔法数字0/1 */
#define CS_RAW_U    0 /*PA6  ADC2_IN3  原理图网络名IU*/
#define CS_RAW_W    1 /*PA4  ADC2_IN17 原理图网络名IW*/
#define CS_RAW_VBUS 2 /*PA5  ADC2_IN13  三相桥母线电压*/

#define VBUS_LPF_ALPHA  0.05f  /* 母线电压低通系数(20kHz调用)：τ≈1ms，截止≈160Hz */

typedef struct
{
    ADC_HandleTypeDef* hadc;       /*电流采集绑定的ADC句柄*/
    uint16_t           raw[3];     /*DMA搬运的内存 raw[CS_RAW_U]/raw[CS_RAW_W]*/
    float              offset[2];  /*零电流时两路的ADC平均计数(标定得到)*/
    float              iu;         /*U相电流(A)*/
    float              iv;         /*V相电流(A) 由iu+iw算得*/
    float              iw;         /*W相电流(A)*/
    float              vbus_raw;   /*原始母线电压*/
    float              vbus;       /*滤波后母线电压*/
    uint8_t            calibrated; /*标定完成标志:0=未完成 1=完成*/
}CurrentSense_t;

extern CurrentSense_t g_current;

void current_sense_init(CurrentSense_t* cs, ADC_HandleTypeDef* hadc);
void current_sense_calibrate(CurrentSense_t* cs);
void current_sense_update(CurrentSense_t* cs);

#endif