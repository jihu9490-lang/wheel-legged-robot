/**
 * @file    bsp_bmi088.c
 * @brief   板载 BMI088 SPI2 驱动（±6g, ±2000 dps）与 24V 恒温加热保护实现。
 */

#include "bsp_bmi088.h"
#include "bsp_dwt.h"
#include "robot_params.h"
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "cmsis_os2.h"
#include <stddef.h>

/* BMI088 加速度计寄存器地址 */
#define BMI088_ACC_CHIP_ID          (0x00U)
#define BMI088_ACC_CHIP_ID_VAL      (0x1EU)
#define BMI088_ACC_XOUT_L           (0x12U)
#define BMI088_ACC_TEMP_M           (0x22U)
#define BMI088_ACC_CONF             (0x40U)
#define BMI088_ACC_RANGE            (0x41U)
#define BMI088_ACC_PWR_CONF         (0x7CU)
#define BMI088_ACC_PWR_CTRL         (0x7DU)
#define BMI088_ACC_SOFTRESET        (0x7EU)

/* BMI088 陀螺仪寄存器地址 */
#define BMI088_GYRO_CHIP_ID         (0x00U)
#define BMI088_GYRO_CHIP_ID_VAL     (0x0FU)
#define BMI088_GYRO_X_L             (0x02U)
#define BMI088_GYRO_RANGE           (0x0FU)
#define BMI088_GYRO_BANDWIDTH       (0x10U)
#define BMI088_GYRO_LPM1            (0x11U)
#define BMI088_GYRO_SOFTRESET       (0x14U)

/* 传感器换算比例：ACC=±6G (m/s^2/LSB)，GYRO=±2000dps (rad/s/LSB) */
#define BMI088_ACC_6G_SEN           ((6.0f * 9.80665f) / 32768.0f)
#define BMI088_GYRO_2000_SEN        ((2000.0f / 32768.0f) * DEG_TO_RAD_F)
#define BMI088_TEMP_FACTOR          (0.125f)
#define BMI088_TEMP_OFFSET          (23.0f)

static float s_heater_err_int = 0.0f;

static void acc_cs_low(void)
{
    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_RESET);
}

static void acc_cs_high(void)
{
    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_SET);
}

static void gyro_cs_low(void)
{
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_RESET);
}

static void gyro_cs_high(void)
{
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_SET);
}

static uint8_t spi2_rw_byte(uint8_t tx)
{
    uint8_t rx = 0U;
    (void)HAL_SPI_TransmitReceive(&hspi2, &tx, &rx, 1U, 10U);
    return rx;
}

static void acc_write_reg(uint8_t reg, uint8_t val)
{
    acc_cs_low();
    (void)spi2_rw_byte(reg & 0x7FU);
    (void)spi2_rw_byte(val);
    acc_cs_high();
}

static uint8_t acc_read_reg(uint8_t reg)
{
    uint8_t val;
    acc_cs_low();
    (void)spi2_rw_byte((uint8_t)(reg | 0x80U));
    (void)spi2_rw_byte(0x55U); /* 加计读操作必丢弃 1 字节 dummy */
    val = spi2_rw_byte(0x55U);
    acc_cs_high();
    return val;
}

static void acc_read_multi(uint8_t reg, uint8_t *buf, uint16_t len)
{
    acc_cs_low();
    (void)spi2_rw_byte((uint8_t)(reg | 0x80U));
    (void)spi2_rw_byte(0x55U); /* 加计多字节读同样先丢弃 1 字节 dummy */
    for (uint16_t i = 0U; i < len; ++i) {
        buf[i] = spi2_rw_byte(0x55U);
    }
    acc_cs_high();
}

static void gyro_write_reg(uint8_t reg, uint8_t val)
{
    gyro_cs_low();
    (void)spi2_rw_byte(reg & 0x7FU);
    (void)spi2_rw_byte(val);
    gyro_cs_high();
}

static uint8_t gyro_read_reg(uint8_t reg)
{
    uint8_t val;
    gyro_cs_low();
    (void)spi2_rw_byte((uint8_t)(reg | 0x80U));
    val = spi2_rw_byte(0x55U);
    gyro_cs_high();
    return val;
}

static void gyro_read_multi(uint8_t reg, uint8_t *buf, uint16_t len)
{
    gyro_cs_low();
    (void)spi2_rw_byte((uint8_t)(reg | 0x80U));
    for (uint16_t i = 0U; i < len; ++i) {
        buf[i] = spi2_rw_byte(0x55U);
    }
    gyro_cs_high();
}

uint8_t bsp_bmi088_init(void)
{
    acc_cs_high();
    gyro_cs_high();
    osDelay(5U);

    /* 1. 唤醒加计 SPI 模式并软复位 */
    (void)acc_read_reg(BMI088_ACC_CHIP_ID);
    bsp_dwt_delay_us(200U);
    acc_write_reg(BMI088_ACC_SOFTRESET, 0xB6U);
    osDelay(50U);

    /* 复位后再次哑读唤醒 SPI */
    (void)acc_read_reg(BMI088_ACC_CHIP_ID);
    bsp_dwt_delay_us(200U);
    if (acc_read_reg(BMI088_ACC_CHIP_ID) != BMI088_ACC_CHIP_ID_VAL) {
        return 0U;
    }

    /* 上电并配置加计：800 Hz Normal, ±6G */
    acc_write_reg(BMI088_ACC_PWR_CTRL, 0x04U);
    osDelay(50U);
    acc_write_reg(BMI088_ACC_PWR_CONF, 0x00U);
    osDelay(5U);
    acc_write_reg(BMI088_ACC_CONF, 0xABU);   /* 0x80(must set) | 0x20(Normal) | 0x0B(800Hz) */
    bsp_dwt_delay_us(200U);
    acc_write_reg(BMI088_ACC_RANGE, 0x01U);  /* ±6G */
    bsp_dwt_delay_us(200U);

    if ((acc_read_reg(BMI088_ACC_CONF) != 0xABU) || (acc_read_reg(BMI088_ACC_RANGE) != 0x01U)) {
        return 0U;
    }

    /* 2. 陀螺仪软复位与配置：±2000 dps, ODR=1000 Hz, BW=116 Hz */
    gyro_write_reg(BMI088_GYRO_SOFTRESET, 0xB6U);
    osDelay(50U);
    if (gyro_read_reg(BMI088_GYRO_CHIP_ID) != BMI088_GYRO_CHIP_ID_VAL) {
        return 0U;
    }

    gyro_write_reg(BMI088_GYRO_RANGE, 0x00U);      /* ±2000 dps */
    bsp_dwt_delay_us(200U);
    gyro_write_reg(BMI088_GYRO_BANDWIDTH, 0x82U);  /* 1000 Hz / 116 Hz */
    bsp_dwt_delay_us(200U);
    gyro_write_reg(BMI088_GYRO_LPM1, 0x00U);       /* Normal mode */
    bsp_dwt_delay_us(200U);

    if ((gyro_read_reg(BMI088_GYRO_RANGE) != 0x00U) || (gyro_read_reg(BMI088_GYRO_LPM1) != 0x00U)) {
        return 0U;
    }

    return 1U;
}

void bsp_bmi088_read(bmi088_raw_data_t *out)
{
    if (out == NULL) {
        return;
    }

    uint8_t buf[6];
    int16_t raw;

    acc_read_multi(BMI088_ACC_XOUT_L, buf, 6U);
    raw = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    out->accel[0] = (float)raw * BMI088_ACC_6G_SEN;
    raw = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    out->accel[1] = (float)raw * BMI088_ACC_6G_SEN;
    raw = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);
    out->accel[2] = (float)raw * BMI088_ACC_6G_SEN;

    gyro_read_multi(BMI088_GYRO_X_L, buf, 6U);
    raw = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    out->gyro[0] = (float)raw * BMI088_GYRO_2000_SEN;
    raw = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    out->gyro[1] = (float)raw * BMI088_GYRO_2000_SEN;
    raw = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);
    out->gyro[2] = (float)raw * BMI088_GYRO_2000_SEN;

    acc_read_multi(BMI088_ACC_TEMP_M, buf, 2U);
    int16_t raw_t = (int16_t)(((uint16_t)buf[0] << 3) | ((uint16_t)buf[1] >> 5));
    if (raw_t > 1023) {
        raw_t -= 2048;
    }
    out->temp_c = (float)raw_t * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
}

void bsp_bmi088_heater_init(void)
{
    s_heater_err_int = 0.0f;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
}

void bsp_bmi088_heater_update(float temp_c, uint8_t enable)
{
    if (enable == 0U) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
        return;
    }

    /* 24V 供电加热电阻保护：最高限幅占空比 50% (Pulse <= 500) */
    const float target_temp = 45.0f;
    float err = target_temp - temp_c;
    if (err < -5.0f) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
        return;
    }
    s_heater_err_int += err * 0.01f;
    if (s_heater_err_int > 15.0f) {
        s_heater_err_int = 15.0f;
    } else if (s_heater_err_int < 0.0f) {
        s_heater_err_int = 0.0f;
    }

    float pulse = 120.0f * err + 15.0f * s_heater_err_int;
    if (pulse < 0.0f) {
        pulse = 0.0f;
    } else if (pulse > 500.0f) {
        pulse = 500.0f;
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, (uint32_t)pulse);
}
