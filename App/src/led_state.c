#include "led_state.h"
#include "led.h"
#include "foc_run.h"
#include "fault.h"

#define LED_FAULT_BLINK_MS   500U   /* 故障灯翻转周期(ms) */

/**
 * @brief LED 状态刷新：主循环轮询调用
 * @note  模式灯跟随当前运行模式(STOP/开环保持上一次)；
 *        故障锁存后立即点亮，之后每 500ms 翻转一次，清除后熄灭
 */
void led_state_task(void)
{
    static Led_Mode_t s_mode = LED_MODE_SPD;
    static uint32_t   s_fault_tick = 0U;
    static uint8_t    s_fault_flashing = 0U;
    uint32_t now = HAL_GetTick();

    /* 模式灯：只区分速度/位置 */
    if (g_foc.mode == FOC_MODE_SPEED)
    {
        if (s_mode != LED_MODE_SPD)
        {
            s_mode = LED_MODE_SPD;
            led_mode_set(LED_MODE_SPD);
        }
    }
    else if (g_foc.mode == FOC_MODE_POSITION)
    {
        if (s_mode != LED_MODE_POS)
        {
            s_mode = LED_MODE_POS;
            led_mode_set(LED_MODE_POS);
        }
    }

    /* 故障灯：锁存故障时闪烁，清除后熄灭 */
    if (fault_is_active())
    {
        if (!s_fault_flashing)
        {
            s_fault_flashing = 1U;
            led_fault_on();
            s_fault_tick = now;
        }
        else if ((uint32_t)(now - s_fault_tick) >= LED_FAULT_BLINK_MS)
        {
            s_fault_tick = now;
            led_fault_toggle();
        }
    }
    else
    {
        if (s_fault_flashing)
        {
            s_fault_flashing = 0U;
            led_fault_off();
        }
    }
}
