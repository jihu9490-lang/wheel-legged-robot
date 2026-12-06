/**
 * @file    bsp_bmi088.h
 * @brief   板载 BMI088 6 轴 IMU SPI2 驱动与 TIM3_CH4 恒温加热控制。
 */

#ifndef USER_BSP_BSP_BMI088_H
#define USER_BSP_BSP_BMI088_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float accel[3];  /**< m/s^2 (传感器本体坐标系) */
    float gyro[3];   /**< rad/s (传感器本体坐标系) */
    float temp_c;    /**< 摄氏度 */
} bmi088_raw_data_t;

uint8_t bsp_bmi088_init(void);
void bsp_bmi088_read(bmi088_raw_data_t *out);
void bsp_bmi088_heater_init(void);
void bsp_bmi088_heater_update(float temp_c, uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif /* USER_BSP_BSP_BMI088_H */
