/**
 * @file    bsp_adc.c
 * @brief   ADC1 + DMA 循环采样电池电压实现（禁用 DMA HT/TC 与 ADC 中断防高频中断风暴）。
 */

#include "bsp_adc.h"
#include "robot_params.h"
#include "adc.h"

#define ADC_DMA_SAMPLES     (64U)

extern DMA_HandleTypeDef hdma_adc1;

static uint16_t s_adc_dma_buf[ADC_DMA_SAMPLES];
static float s_vbat_filtered = 24.0f;

void bsp_adc_init(void)
{
    (void)HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_dma_buf, ADC_DMA_SAMPLES);

    /* 关键保护：Continuous + Circular DMA 速率极高，必须关掉 HT/TC 与 ADC 中断防止吃满 CPU */
    __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT | DMA_IT_TC);
    HAL_NVIC_DisableIRQ(DMA1_Stream3_IRQn);
    HAL_NVIC_DisableIRQ(ADC_IRQn);
}

float bsp_adc_get_vbat(void)
{
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < ADC_DMA_SAMPLES; ++i) {
        sum += s_adc_dma_buf[i];
    }
    float raw_avg = (float)sum / (float)ADC_DMA_SAMPLES;
    float v_pin = (raw_avg / 65535.0f) * 3.3f;
    float v_bat = v_pin * VBAT_DIVIDER_RATIO;
    s_vbat_filtered = 0.95f * s_vbat_filtered + 0.05f * v_bat;
    return s_vbat_filtered;
}
