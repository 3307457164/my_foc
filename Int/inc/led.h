/**
 * @file    led.h
 * @brief   LED 接口
 */

#ifndef __LED_H
#define __LED_H

#include "main.h"

typedef enum
{
    LED_MODE_SPD = 0,   /* 速度模式：LED_MODE 输出高 */
    LED_MODE_POS,       /* 位置模式：LED_MODE 输出低 */
} Led_Mode_t;

void led_init_all(void);

void led_fault_on(void);
void led_fault_off(void);
void led_fault_toggle(void);

void led_mode_set(Led_Mode_t mode);

#endif
