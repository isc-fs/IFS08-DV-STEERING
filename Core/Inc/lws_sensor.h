#ifndef LWS_SENSOR_H
#define LWS_SENSOR_H

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"
#include <stdint.h>

typedef struct {
    float   angle;          // degrees, 0.1 deg resolution
    float   speed;          // deg/s, 4 deg/s resolution
    uint8_t ok;             // 1 = data valid
    uint8_t calibrated;     // 1 = sensor calibrated
    uint8_t trimmed;        // 1 = sensor trimmed
    uint8_t angleValid;     // 0 if sentinel 0x7FFF
    uint8_t speedValid;     // 0 if sentinel 0xFF
} LwsData;

// Process a received CAN frame — call from the RX callback.
// Returns 1 if the frame belonged to the LWS, 0 otherwise.
uint8_t lwsProcessFrame(uint32_t canId, uint8_t *data);

// Calibrate the sensor — the wheel must be straight before calling.
HAL_StatusTypeDef lwsCalibrate(FDCAN_HandleTypeDef *hfdcan);

// Read the latest processed data.
LwsData lwsGetData(void);

// Dump the latest data to the console.
void lwsPrintData(void);

#endif
