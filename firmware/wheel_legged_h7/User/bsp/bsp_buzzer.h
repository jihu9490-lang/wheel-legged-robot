/**
 * @file    bsp_buzzer.h
 * @brief   TIM12_CH2 (PB15) 无源蜂鸣器提示音驱动。
 */

#ifndef USER_BSP_BSP_BUZZER_H
#define USER_BSP_BSP_BUZZER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void bsp_buzzer_init(void);
void bsp_buzzer_set(uint16_t freq_hz, uint8_t duty_pct);
void bsp_buzzer_off(void);

#ifdef __cplusplus
}
#endif

#endif /* USER_BSP_BSP_BUZZER_H */
