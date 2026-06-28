/* Host-build stub for the FDCAN portion of the HAL. See
 * stm32h7xx_hal.h in this directory for rationale. */
#pragma once

#include <stdint.h>
#include "stm32h7xx_hal.h"

typedef struct {
    void *Instance;
} FDCAN_HandleTypeDef;

typedef struct {
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t TxFrameType;
    uint32_t DataLength;
    uint32_t ErrorStateIndicator;
    uint32_t BitRateSwitch;
    uint32_t FDFormat;
    uint32_t TxEventFifoControl;
    uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;

#define FDCAN_STANDARD_ID    0u
#define FDCAN_DATA_FRAME     0u
#define FDCAN_DLC_BYTES_1    1u
#define FDCAN_DLC_BYTES_2    2u
#define FDCAN_DLC_BYTES_4    4u
#define FDCAN_DLC_BYTES_8    8u
#define FDCAN_ESI_ACTIVE     0u
#define FDCAN_ESI_PASSIVE    0u
#define FDCAN_BRS_OFF        0u
#define FDCAN_CLASSIC_CAN    0u
#define FDCAN_NO_TX_EVENTS   0u

static inline HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(
        FDCAN_HandleTypeDef *h,
        FDCAN_TxHeaderTypeDef *hdr,
        uint8_t *data) {
    (void)h; (void)hdr; (void)data;
    return HAL_OK;
}
