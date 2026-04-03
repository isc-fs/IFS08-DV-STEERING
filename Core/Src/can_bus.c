#include "can_bus.h"
#include <stdio.h>

HAL_StatusTypeDef CAN_Bus_Init(FDCAN_HandleTypeDef *hfdcan){
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000;
    filter.FilterID2    = 0x000;

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK) {
        printf("ERROR: Fallo al configurar filtro CAN\r\n");
        return HAL_ERROR;
    }

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        printf("ERROR: Fallo al iniciar CAN\r\n");
        return HAL_ERROR;
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        printf("ERROR: Fallo al activar notificaciones CAN\r\n");
        return HAL_ERROR;
    }

    printf("CAN Bus iniciado correctamente\r\n");
    return HAL_OK;
}

void CAN_Bus_CheckErrors(FDCAN_HandleTypeDef *hfdcan)
{
    uint32_t error = HAL_FDCAN_GetError(hfdcan);
    if (error != HAL_FDCAN_ERROR_NONE) {
        printf("Error CAN: 0x%08lX\r\n", error);
        HAL_FDCAN_Start(hfdcan);
    }

    uint32_t psr = hfdcan->Instance->PSR;
    uint32_t lec = psr & FDCAN_PSR_LEC_Msk;
    if (lec != 0) {
        printf("Error de protocolo LEC: %lu\r\n", lec);
    }
}