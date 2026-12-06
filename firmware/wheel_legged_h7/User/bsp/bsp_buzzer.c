/**
 * @file    bsp_buzzer.c
 * @brief   TIM12_CH2 无源蜂鸣器 PWM 驱动实现（定时器基准计数时钟 1 MHz）。
 */

#include "bsp_buzzer.h"
#include "tim.h"

void bsp_buzzer_init(void)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
    (void)HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
}

void bsp_buzzer_set(uint16_t freq_hz, uint8_t duty_pct)
{
    if ((freq_hz < 100U) || (duty_pct == 0U)) {
        bsp_buzzer_off();
        return;
    }
    if (duty_pct > 50U) {
        duty_pct = 50U;
    }
    uint32_t arr = (1000000UL / (uint32_t)freq_hz) - 1UL;
    uint32_t ccr = ((arr + 1UL) * (uint32_t)duty_pct) / 100UL;
    __HAL_TIM_SET_AUTORELOAD(&htim12, arr);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, ccr);
}

void bsp_buzzer_off(void)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
}
