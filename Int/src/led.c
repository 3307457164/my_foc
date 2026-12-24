/**
 * @file    led.c
 * @brief   LED 接口实现
 */

#include "led.h"

/**
 * @brief  初始化全部 LED
 * @note   故障灯低电平点亮，因此初始化时输出高电平熄灭。
 *         模式灯默认速度模式，输出高电平。
 */
void led_init_all(void)
{
    led_mode_set(LED_MODE_SPD);
    led_fault_off();
}

/**
 * @brief  故障灯常亮
 */
void led_fault_on(void)
{
    HAL_GPIO_WritePin(LED_FAULT_GPIO_Port, LED_FAULT_Pin, GPIO_PIN_RESET);
}

/**
 * @brief  故障灯熄灭
 */
void led_fault_off(void)
{
    HAL_GPIO_WritePin(LED_FAULT_GPIO_Port, LED_FAULT_Pin, GPIO_PIN_SET);
}

/**
 * @brief  翻转故障灯
 */
void led_fault_toggle(void)
{
    HAL_GPIO_TogglePin(LED_FAULT_GPIO_Port, LED_FAULT_Pin);
}

/**
 * @brief  设置电机模式指示灯
 * @param  mode 速度模式或位置模式
 * @note   引脚输出高：LED_MODE_SPD 亮
 *         引脚输出低：LED_MODE_POS 亮
 */
void led_mode_set(Led_Mode_t mode)
{
    if (mode == LED_MODE_SPD) HAL_GPIO_WritePin(LED_MODE_GPIO_Port, LED_MODE_Pin, GPIO_PIN_SET);
    else HAL_GPIO_WritePin(LED_MODE_GPIO_Port, LED_MODE_Pin, GPIO_PIN_RESET);
}
