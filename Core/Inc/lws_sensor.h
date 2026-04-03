#ifndef LWS_SENSOR_H
#define LWS_SENSOR_H

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"
#include <stdint.h>

typedef struct {
    float   angle;          // grados, resolución 0.1°
    float   speed;          // grados/s, resolución 4°/s
    uint8_t ok;             // 1 = datos válidos
    uint8_t calibrated;     // 1 = sensor calibrado
    uint8_t trimmed;        // 1 = sensor con trim
    uint8_t angle_valid;    // 0 si sentinel 0x7FFF
    uint8_t speed_valid;    // 0 si sentinel 0xFF
} LWS_Data_t;

// Procesar un frame CAN recibido — llamar desde el callback RX
// Devuelve 1 si el frame era del LWS, 0 si no
uint8_t LWS_ProcessFrame(uint32_t can_id, uint8_t *data);

// Calibrar el sensor — volante recto antes de llamar
HAL_StatusTypeDef LWS_Calibrate(FDCAN_HandleTypeDef *hfdcan);

// Obtener los últimos datos procesados
LWS_Data_t LWS_GetData(void);

// Imprimir los últimos datos por consola
void LWS_PrintData(void);

#endif