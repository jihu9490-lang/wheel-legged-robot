/**
 * @file    bsp_adc.h
 * @brief   ADC1 (PA5 / INP19) + DMA1_Stream3 电池电压采集驱动。
 */

#ifndef USER_BSP_BSP_ADC_H
#define USER_BSP_BSP_ADC_H

#ifdef __cplusplus
extern "C" {
#endif

void bsp_adc_init(void);
float bsp_adc_get_vbat(void);

#ifdef __cplusplus
}
#endif

#endif /* USER_BSP_BSP_ADC_H */
