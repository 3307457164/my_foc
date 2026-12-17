#include "motor_driver.h"

static uint8_t s_enable=0;//0失能,1使能

void motor_driver_init(void)
{
    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
}

void motor_driver_disable(void)
{
    /*立即切断功率管的PWM输出,但保留控制器的时基和采样系统继续工作*/
    __HAL_TIM_MOE_DISABLE(&htim1);
    /*失能栅极驱动*/
    HAL_GPIO_WritePin(SD_U_GPIO_Port, SD_U_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SD_V_GPIO_Port, SD_V_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SD_W_GPIO_Port, SD_W_Pin, GPIO_PIN_RESET);
    s_enable = 0;
}

void motor_driver_enable(void)
{
    if(s_enable) return;
    /* 1) 先把三相写成同一个占空比(零矢量)，保证开闸瞬间不给电机任何电压 */
    TIM1->CCR1 = (uint32_t)UVW_ARR / 2u;
    TIM1->CCR2 = (uint32_t)UVW_ARR / 2u;
    TIM1->CCR3 = (uint32_t)UVW_ARR / 2u;
    /* 2) 放开栅极驱动的 SD */
    HAL_GPIO_WritePin(SD_U_GPIO_Port, SD_U_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SD_V_GPIO_Port, SD_V_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SD_W_GPIO_Port, SD_W_Pin, GPIO_PIN_SET);
    /* 3) 最后开 MOE，让 PWM 真正出去 */
    __HAL_TIM_MOE_ENABLE(&htim1);
    s_enable = 1;
}

void motor_drive_pwm_update(Foc_t* foc_param)
{
    // 1. 将算法算出的标幺占空比（0~1）转换为 CCR 整数值
    uint32_t ccr_u = (uint32_t)(foc_param->duty_u * UVW_ARR + 0.5f);
    uint32_t ccr_v = (uint32_t)(foc_param->duty_v * UVW_ARR + 0.5f);
    uint32_t ccr_w = (uint32_t)(foc_param->duty_w * UVW_ARR + 0.5f);

    // 2. 硬件限幅（防止溢出）
    ccr_u = (ccr_u > UVW_ARR) ? UVW_ARR : ccr_u;
    ccr_v = (ccr_v > UVW_ARR) ? UVW_ARR : ccr_v;
    ccr_w = (ccr_w > UVW_ARR) ? UVW_ARR : ccr_w;

    // 3. 写入硬件寄存器（此处直接操作寄存器，也可以调用HAL宏）
    TIM1->CCR1 = ccr_u;
    TIM1->CCR2 = ccr_v;
    TIM1->CCR3 = ccr_w;
}