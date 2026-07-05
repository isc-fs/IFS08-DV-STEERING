#ifndef LWS_SENSOR_H
#define LWS_SENSOR_H

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"
#include <stdint.h>
#include <stdbool.h>

// Tiempo maximo sin recibir un frame 0x2B0 antes de considerar el LWS
// caido/no vigente. A 100 Hz de emision del sensor esto tolera ~10 frames
// perdidos. Ajustar en banco segun la cadencia real del LWS.
#define LWS_TIMEOUT_MS 100u

typedef struct {
    float   angle;          // grados, resolución 0.1°
    float   speed;          // grados/s, resolución 4°/s
    uint8_t ok;             // 1 = datos válidos
    uint8_t calibrated;     // 1 = sensor calibrado
    uint8_t trimmed;        // 1 = sensor con trim
    uint8_t angle_valid;    // 0 si sentinel 0x7FFF
    uint8_t speed_valid;    // 0 si sentinel 0xFF
} LWS_Data_t;

// Procesar un frame CAN recibido — llamar desde el callback RX.
// len = numero de bytes de datos del frame; se rechaza (return 0) un frame
// 0x2B0 mas corto que los campos que se leen (evita parsear bytes residuales).
// Devuelve 1 si el frame era del LWS y valido, 0 si no.
uint8_t LWS_ProcessFrame(uint32_t can_id, uint8_t *data, uint8_t len);

// true si el ultimo frame 0x2B0 llego hace menos de LWS_TIMEOUT_MS.
bool LWS_Fresca(void);

// Gate de salud unico: datos validos, sensor calibrado y frame vigente.
// Toda la logica de seguridad basada en LWS debe pasar por aqui.
bool LWS_Sano(void);

// Calibrar el sensor — volante recto antes de llamar
HAL_StatusTypeDef LWS_Calibrate(FDCAN_HandleTypeDef *hfdcan);

// Obtener los últimos datos procesados
LWS_Data_t LWS_GetData(void);

// Imprimir los últimos datos por consola
void LWS_PrintData(void);

#endif