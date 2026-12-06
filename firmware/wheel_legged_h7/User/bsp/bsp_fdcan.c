/**
 * @file    bsp_fdcan.c
 * @brief   STM32H7 FDCAN1 / FDCAN2 经典 CAN 驱动实现。
 */

#include "bsp_fdcan.h"
#include <stddef.h>

static fdcan_rx_cb_t s_can1_rx_cb = NULL;
static fdcan_rx_cb_t s_can2_rx_cb = NULL;

static uint8_t fdcan_config_and_start(FDCAN_HandleTypeDef *hfdcan)
{
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0U;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0x000U;
    filter.FilterID2 = 0x000U;

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK) {
        return 0U;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        return 0U;
    }
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        return 0U;
    }
    if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK) {
        return 0U;
    }
    return 1U;
}

void bsp_fdcan_register_callbacks(fdcan_rx_cb_t can1_cb, fdcan_rx_cb_t can2_cb)
{
    s_can1_rx_cb = can1_cb;
    s_can2_rx_cb = can2_cb;
}

uint8_t bsp_fdcan_init(void)
{
    uint8_t ok1 = fdcan_config_and_start(&hfdcan1);
    uint8_t ok2 = fdcan_config_and_start(&hfdcan2);
    return (ok1 != 0U) && (ok2 != 0U) ? 1U : 0U;
}

uint8_t bsp_fdcan_send_std(FDCAN_HandleTypeDef *hfdcan, uint32_t std_id, const uint8_t data[8])
{
    if ((hfdcan == NULL) || (data == NULL)) {
        return 0U;
    }
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U) {
        return 0U;
    }

    FDCAN_TxHeaderTypeDef hdr = {0};
    hdr.Identifier = std_id;
    hdr.IdType = FDCAN_STANDARD_ID;
    hdr.TxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = FDCAN_DLC_BYTES_8;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch = FDCAN_BRS_OFF;
    hdr.FDFormat = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker = 0U;

    return (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &hdr, data) == HAL_OK) ? 1U : 0U;
}

void HAL_FDCAN_RxFifo0MsgPendingCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) {
        return;
    }

    FDCAN_RxHeaderTypeDef rx_hdr;
    uint8_t rx_data[8];

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_hdr, rx_data) != HAL_OK) {
            break;
        }
        if (rx_hdr.IdType != FDCAN_STANDARD_ID) {
            continue;
        }
        if ((hfdcan->Instance == FDCAN1) && (s_can1_rx_cb != NULL)) {
            s_can1_rx_cb(rx_hdr.Identifier, rx_data);
        } else if ((hfdcan->Instance == FDCAN2) && (s_can2_rx_cb != NULL)) {
            s_can2_rx_cb(rx_hdr.Identifier, rx_data);
        }
    }
}
