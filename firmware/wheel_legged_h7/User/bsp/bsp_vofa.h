/**
 * @file    bsp_vofa.h
 * @brief   VOFA+ JustFloat 16 通道波形发送（USB CDC + USART1 DMA 双通道）。
 */

#ifndef USER_BSP_BSP_VOFA_H
#define USER_BSP_BSP_VOFA_H

#ifdef __cplusplus
extern "C" {
#endif

#define VOFA_CHANNEL_COUNT  (16U)

void bsp_vofa_init(void);
void bsp_vofa_send_justfloat(const float channels[VOFA_CHANNEL_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* USER_BSP_BSP_VOFA_H */
