#ifndef CAN_BUS_H
#define CAN_BUS_H

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"
#include <stdint.h>

HAL_StatusTypeDef canBusInit(FDCAN_HandleTypeDef *hfdcan);
void canBusCheckErrors(FDCAN_HandleTypeDef *hfdcan);

#endif
