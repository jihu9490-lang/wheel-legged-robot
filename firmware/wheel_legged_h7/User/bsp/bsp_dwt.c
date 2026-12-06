/**
 * @file    bsp_dwt.c
 * @brief   基于 Cortex-M7 DWT->CYCCNT 的微秒级精密计时实现。
 */

#include "bsp_dwt.h"
#include "main.h"

static uint32_t s_cpu_freq_mhz = 480U;
static float s_inv_cpu_freq_hz = 1.0f / 480000000.0f;

void bsp_dwt_init(uint32_t cpu_freq_hz)
{
    if (cpu_freq_hz >= 1000000U) {
        s_cpu_freq_mhz = cpu_freq_hz / 1000000U;
        s_inv_cpu_freq_hz = 1.0f / (float)cpu_freq_hz;
    }
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t bsp_dwt_get_cyc(void)
{
    return DWT->CYCCNT;
}

uint32_t bsp_dwt_get_us(void)
{
    return DWT->CYCCNT / s_cpu_freq_mhz;
}

void bsp_dwt_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * s_cpu_freq_mhz;
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {
        __NOP();
    }
}

float bsp_dwt_get_dt(uint32_t *last_cyc)
{
    if (last_cyc == NULL) {
        return 0.0f;
    }
    uint32_t now = DWT->CYCCNT;
    uint32_t diff = now - (*last_cyc);
    *last_cyc = now;
    return (float)diff * s_inv_cpu_freq_hz;
}
