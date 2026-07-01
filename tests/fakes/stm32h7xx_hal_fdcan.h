#ifndef FAKE_STM32H7XX_HAL_FDCAN_H
#define FAKE_STM32H7XX_HAL_FDCAN_H

#include "stm32h7xx_hal.h"

typedef struct { int _unused; } FDCAN_HandleTypeDef;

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

typedef struct {
    uint32_t Identifier;
} FDCAN_RxHeaderTypeDef;

#define FDCAN_STANDARD_ID  0u
#define FDCAN_DATA_FRAME   0u
#define FDCAN_ESI_ACTIVE   0u
#define FDCAN_ESI_PASSIVE  1u
#define FDCAN_BRS_OFF      0u
#define FDCAN_CLASSIC_CAN  0u
#define FDCAN_NO_TX_EVENTS 0u

/*
 * Real ST HAL encodes DLC as a bit-shifted field; here it is just the
 * plain byte count. Nothing in this codebase decodes the value, so the
 * fake is free to pick a simpler convention.
 */
#define FDCAN_DLC_BYTES_1 1u
#define FDCAN_DLC_BYTES_2 2u
#define FDCAN_DLC_BYTES_4 4u
#define FDCAN_DLC_BYTES_8 8u

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                                 FDCAN_TxHeaderTypeDef *pTxHeader,
                                                 uint8_t *pTxData);

#endif
