/**
 * @file    bsp_rc.c
 * @brief   UART5 DMA + IDLE 通用遥控接收实现（支持 DBUS 18B 与标准 SBUS 25B）。
 */

#include "bsp_rc.h"
#include "robot_params.h"
#include "main.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#define RC_DMA_BUF_LEN      (64U)
#define DBUS_FRAME_LEN      (18U)
#define SBUS_FRAME_LEN      (25U)
#define DBUS_CH_OFFSET      (1024)
#define DBUS_CH_SCALE       (660.0f)

extern DMA_HandleTypeDef hdma_uart5_rx;

static uint8_t s_rc_dma_buf[RC_DMA_BUF_LEN];
static uint16_t s_rc_last_pos = 0U;
static rc_input_t s_rc_input = {0};

static float clamp_unit(float v)
{
    if (v > 1.0f) {
        return 1.0f;
    }
    if (v < -1.0f) {
        return -1.0f;
    }
    return v;
}

static rc_switch_t map_sbus_3pos(uint16_t raw)
{
    if (raw < 600U) {
        return RC_SW_UP;
    }
    if (raw > 1400U) {
        return RC_SW_DOWN;
    }
    return RC_SW_MID;
}

static void parse_dbus_frame(const uint8_t *buf, rc_input_t *out)
{
    int16_t ch0 = (int16_t)(((uint16_t)buf[0] | ((uint16_t)buf[1] << 8)) & 0x07FFU) - DBUS_CH_OFFSET;
    int16_t ch1 = (int16_t)((((uint16_t)buf[1] >> 3) | ((uint16_t)buf[2] << 5)) & 0x07FFU) - DBUS_CH_OFFSET;
    int16_t ch2 = (int16_t)((((uint16_t)buf[2] >> 6) | ((uint16_t)buf[3] << 2) |
                             ((uint16_t)buf[4] << 10)) & 0x07FFU) - DBUS_CH_OFFSET;
    int16_t ch3 = (int16_t)((((uint16_t)buf[4] >> 1) | ((uint16_t)buf[5] << 7)) & 0x07FFU) - DBUS_CH_OFFSET;

    uint8_t s1 = (uint8_t)((buf[5] >> 4) & 0x03U);
    uint8_t s2 = (uint8_t)(((buf[5] >> 4) & 0x0CU) >> 2);

    if ((ch0 < -700) || (ch0 > 700) || (ch1 < -700) || (ch1 > 700) ||
        (ch2 < -700) || (ch2 > 700) || (ch3 < -700) || (ch3 > 700) ||
        (s1 == 0U) || (s2 == 0U)) {
        return;
    }

    /* DR16 右拨杆 s1=buf[5][5:4], 左拨杆 s2=buf[5][7:6]：对齐 RoboMaster 习惯 */
    out->vx_norm   = clamp_unit((float)ch3 / DBUS_CH_SCALE);  /* 左摇杆上下前进 */
    out->yaw_norm  = clamp_unit(-(float)ch0 / DBUS_CH_SCALE); /* 右摇杆左右转向（左转为正） */
    out->leg_norm  = clamp_unit((float)ch1 / DBUS_CH_SCALE);  /* 右摇杆上下调腿长 */
    out->sw_r      = (rc_switch_t)s1;
    out->sw_l      = (rc_switch_t)s2;
    out->valid     = 1U;
    out->rx_tick_ms = HAL_GetTick();
}

static void parse_sbus_frame(const uint8_t *buf, rc_input_t *out)
{
    if ((buf[0] != 0x0FU) || ((buf[23] & 0x0CU) != 0U)) {
        return;
    }
    uint16_t ch[6];
    ch[0] = (uint16_t)((buf[1] | (buf[2] << 8)) & 0x07FFU);
    ch[1] = (uint16_t)(((buf[2] >> 3) | (buf[3] << 5)) & 0x07FFU);
    ch[2] = (uint16_t)(((buf[3] >> 6) | (buf[4] << 2) | (buf[5] << 10)) & 0x07FFU);
    ch[3] = (uint16_t)(((buf[5] >> 1) | (buf[6] << 7)) & 0x07FFU);
    ch[4] = (uint16_t)(((buf[6] >> 4) | (buf[7] << 4)) & 0x07FFU);
    ch[5] = (uint16_t)(((buf[7] >> 7) | (buf[8] << 1) | (buf[9] << 9)) & 0x07FFU);

    out->vx_norm   = clamp_unit(((float)ch[1] - 992.0f) / 820.0f);
    out->yaw_norm  = clamp_unit(-((float)ch[0] - 992.0f) / 820.0f);
    out->leg_norm  = clamp_unit(((float)ch[2] - 992.0f) / 820.0f);
    out->sw_r      = map_sbus_3pos(ch[4]);
    out->sw_l      = map_sbus_3pos(ch[5]);
    out->valid     = 1U;
    out->rx_tick_ms = HAL_GetTick();
}

static void start_uart5_idle_dma(void)
{
    s_rc_last_pos = 0U;
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart5, s_rc_dma_buf, RC_DMA_BUF_LEN);
    __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);
}

void bsp_rc_init(void)
{
    memset(&s_rc_input, 0, sizeof(s_rc_input));
    s_rc_input.sw_l = RC_SW_DOWN;
    s_rc_input.sw_r = RC_SW_DOWN;
    start_uart5_idle_dma();
}

void bsp_rc_get_input(rc_input_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *out = s_rc_input;
    taskEXIT_CRITICAL();
}

uint32_t bsp_rc_get_last_rx_ms(void)
{
    uint32_t tick;
    taskENTER_CRITICAL();
    tick = s_rc_input.rx_tick_ms;
    taskEXIT_CRITICAL();
    return tick;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != UART5) {
        return;
    }

    if ((Size == s_rc_last_pos) || (Size > RC_DMA_BUF_LEN)) {
        return;
    }

    uint16_t len = (Size > s_rc_last_pos)
                       ? (Size - s_rc_last_pos)
                       : (uint16_t)(RC_DMA_BUF_LEN - s_rc_last_pos + Size);
    uint8_t frame[RC_DMA_BUF_LEN];
    for (uint16_t i = 0U; i < len; ++i) {
        uint16_t idx = (uint16_t)((s_rc_last_pos + i) % RC_DMA_BUF_LEN);
        frame[i] = s_rc_dma_buf[idx];
    }
    s_rc_last_pos = (Size >= RC_DMA_BUF_LEN) ? 0U : Size;

#if (RC_PROTOCOL_MODE == RC_PROTO_DBUS)
    if (len == DBUS_FRAME_LEN) {
        parse_dbus_frame(frame, &s_rc_input);
    }
#elif (RC_PROTOCOL_MODE == RC_PROTO_SBUS)
    if (len == SBUS_FRAME_LEN) {
        parse_sbus_frame(frame, &s_rc_input);
    }
#else
    (void)frame;
    (void)parse_dbus_frame;
    (void)parse_sbus_frame;
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART5) {
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_PEF | UART_CLEAR_NEF);
        (void)HAL_UART_AbortReceive(huart);
        start_uart5_idle_dma();
    }
}
