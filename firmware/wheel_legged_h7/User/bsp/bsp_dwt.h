/**
 * @file    bsp_dwt.h
 * @brief   基于 Cortex-M7 DWT->CYCCNT 的微秒级精密计时与延时模块。
 */

#ifndef USER_BSP_BSP_DWT_H
#define USER_BSP_BSP_DWT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void bsp_dwt_init(uint32_t cpu_freq_hz);
uint32_t bsp_dwt_get_cyc(void);
uint32_t bsp_dwt_get_us(void);
void bsp_dwt_delay_us(uint32_t us);
float bsp_dwt_get_dt(uint32_t *last_cyc);

#ifdef __cplusplus
}
#endif

#endif /* USER_BSP_BSP_DWT_H */
