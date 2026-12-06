/**
 * @file    bsp_vofa.c
 * @brief   VOFA+ JustFloat 波形发送实现（含 USB 枚举状态判空防死机保护）。
 */

#include "bsp_vofa.h"
#include "robot_params.h"
#include "usart.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceHS;

typedef struct __attribute__((packed)) {
    float ch[VOFA_CHANNEL_COUNT];
    uint8_t tail[4];
} vofa_justfloat_frame_t;

static vofa_justfloat_frame_t s_frame_usb;
static vofa_justfloat_frame_t s_frame_uart;

void bsp_vofa_init(void)
{
    static const uint8_t jf_tail[4] = { 0x00U, 0x00U, 0x80U, 0x7FU };
    memset(&s_frame_usb, 0, sizeof(s_frame_usb));
    memset(&s_frame_uart, 0, sizeof(s_frame_uart));
    memcpy(s_frame_usb.tail, jf_tail, 4U);
    memcpy(s_frame_uart.tail, jf_tail, 4U);
}

void bsp_vofa_send_justfloat(const float channels[VOFA_CHANNEL_COUNT])
{
    if (channels == NULL) {
        return;
    }

#if (VOFA_USE_USB_CDC == 1)
    if ((hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED) && (hUsbDeviceHS.pClassData != NULL)) {
        memcpy(s_frame_usb.ch, channels, sizeof(s_frame_usb.ch));
        (void)CDC_Transmit_HS((uint8_t *)&s_frame_usb, (uint16_t)sizeof(s_frame_usb));
    }
#endif

#if (VOFA_USE_USART1 == 1)
    if (huart1.gState == HAL_UART_STATE_READY) {
        memcpy(s_frame_uart.ch, channels, sizeof(s_frame_uart.ch));
        (void)HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&s_frame_uart, (uint16_t)sizeof(s_frame_uart));
    }
#endif
}
