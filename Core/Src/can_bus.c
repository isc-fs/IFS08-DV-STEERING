#include "can_bus.h"
#include <stdio.h>

HAL_StatusTypeDef canBusInit(FDCAN_HandleTypeDef *hfdcan){
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000;
    filter.FilterID2    = 0x000;

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK) {
        printf("ERROR: failed to configure CAN filter\r\n");
        return HAL_ERROR;
    }

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        printf("ERROR: failed to start CAN\r\n");
        return HAL_ERROR;
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        printf("ERROR: failed to activate CAN notifications\r\n");
        return HAL_ERROR;
    }

    printf("CAN bus started successfully\r\n");
    return HAL_OK;
}

void canBusCheckErrors(FDCAN_HandleTypeDef *hfdcan)
{
    uint32_t error = HAL_FDCAN_GetError(hfdcan);
    if (error != HAL_FDCAN_ERROR_NONE) {
        printf("CAN error: 0x%08lX\r\n", error);
        HAL_FDCAN_Start(hfdcan);
    }

    uint32_t psr = hfdcan->Instance->PSR;
    uint32_t lec = psr & FDCAN_PSR_LEC_Msk;
    if (lec != 0) {
        printf("LEC protocol error: %lu\r\n", lec);
    }
}
