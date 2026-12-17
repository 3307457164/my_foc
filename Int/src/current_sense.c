#include "current_sense.h"

CurrentSense_t g_current;

/**
 * @brief 电流采集初始化
 * @param cs 电流采集结构体指针
 * @param hadc 电流采集绑定的ADC句柄
 */

void current_sense_init(CurrentSense_t* cs,ADC_HandleTypeDef* hadc)
{
    cs->hadc = hadc;
    cs->offset[CS_RAW_U] = 0.0f;
    cs->offset[CS_RAW_W] = 0.0f;
    cs->iu = 0.0f;
    cs->iv = 0.0f;
    cs->iw = 0.0f;
    cs->calibrated = 0;
    cs->vbus_raw  = VBUS_NOMINAL; 
    cs->vbus = VBUS_NOMINAL;

    /* CH4 不接引脚,只借它的 OC4REF 触发 TRGO,定时器一跑 ADC 就在那一刻采样 */
    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_4);
    TIM1->CCR4 = MOTOR_SAMPLE_CCR;   /* 峰顶=下桥导通窗口正中心 */
    HAL_ADCEx_Calibration_Start(cs->hadc,ADC_SINGLE_ENDED);
    HAL_ADC_Start_DMA(cs->hadc,(uint32_t*)cs->raw,3);
}

/**
 * @brief 计算电流采集两相的固定偏移 1ms取一次DMA数据 取1000次平均
 * @param cs 电流采集结构体指针
 */
void current_sense_calibrate(CurrentSense_t* cs)
{
    uint32_t sum_u = 0;
    uint32_t sum_w = 0;

    //每间隔1ms采样一次 读一次DMA搬运的数据 累加1000次求平均
    for(uint32_t i = 0; i < CS_CALIB_SAMPLES; i++)
    {
       sum_u += cs->raw[CS_RAW_U];
       sum_w += cs->raw[CS_RAW_W];
       HAL_Delay(CS_CALIB_INTERVAL);  
    }
    
    cs->offset[CS_RAW_U] = (float)sum_u / (float)CS_CALIB_SAMPLES;
    cs->offset[CS_RAW_W] = (float)sum_w / (float)CS_CALIB_SAMPLES;
    cs->calibrated       = 1;//偏移标定完成
}

/**
 * @brief    读DMA搬运的外设采集的电流值放到电流采集结构体
 * @param cs 电流采集结构体指针
 */
void current_sense_update(CurrentSense_t* cs)
{
    float du = ((float)cs->raw[CS_RAW_U] - cs->offset[CS_RAW_U]) * CS_AMP_PER_COUNT;
    float dw = ((float)cs->raw[CS_RAW_W] - cs->offset[CS_RAW_W]) * CS_AMP_PER_COUNT;

    cs->iu = CS_SIGN_IU *du;
    cs->iw = CS_SIGN_IW *dw;
    cs->iv = -(cs->iu + cs->iw);

    cs->vbus_raw = (float)cs->raw[CS_RAW_VBUS] * CS_VBUS_PER_COUNT;
    cs->vbus = VBUS_LPF_ALPHA * cs->vbus_raw + (1.0f-VBUS_LPF_ALPHA ) * cs->vbus;
}