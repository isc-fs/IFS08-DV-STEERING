#ifndef LWS_SENSOR_H
#define LWS_SENSOR_H

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"
#include <stdint.h>
#include <stdbool.h>

// Tiempo maximo sin recibir un frame 0x2B0 antes de considerar el LWS
// caido/no vigente. El datasheet (Bosch LWS F02U.V02.894-01) fija la
// cadencia en 100 Hz / 10 ms, asi que esto tolera ~10 frames perdidos.
#define LWS_TIMEOUT_MS 100u

// Confirmacion de la calibracion CCW: tras cada comando 0x7C0 se espera a
// que el propio sensor refleje el efecto en el bit CAL de 0x2B0 (a 100 Hz,
// 500 ms son ~50 frames de margen). El cero se da por bueno si el angulo
// reportado queda dentro de +-LWS_CAL_TOL_DEG.
#define LWS_CAL_CONFIRM_TIMEOUT_MS 500u
#define LWS_CAL_TOL_DEG            1.0f

typedef struct {
    float   angle;          // grados, resolución 0.1°, rango +-780°
    float   speed;          // grados/s, SIN signo: 0..1016°/s, resolución 4°/s
    uint8_t ok;             // bit0 status: 1 = sin fallo interno (0 = failure mode)
    uint8_t calibrated;     // bit1 status: 1 = sensor calibrado
    uint8_t trimmed;        // bit2 status: 1 = sensor con trim (0 se trata como fallo, OK=0)
    uint8_t angle_valid;    // 0 si sentinel 0x7FFF (sensor sin calibrar o en fallo)
    uint8_t speed_valid;    // 0 si sentinel 0xFF
} LWS_Data_t;

// Procesar un frame CAN recibido — llamar desde el callback RX.
// len = numero de bytes de datos del frame; se rechaza (return 0) un frame
// 0x2B0 mas corto que los campos que se leen (evita parsear bytes residuales).
// Devuelve 1 si el frame era del LWS y valido, 0 si no.
uint8_t LWS_ProcessFrame(uint32_t can_id, uint8_t *data, uint8_t len);

// true si el ultimo frame 0x2B0 llego hace menos de LWS_TIMEOUT_MS.
bool LWS_Fresca(void);

// Gate de salud unico: sin fallo interno (OK), datos validos, sensor
// calibrado y frame vigente. Toda la logica de seguridad basada en LWS
// debe pasar por aqui.
bool LWS_Sano(void);

// Calibrar el sensor -- volante recto antes de llamar. Secuencia del
// datasheet: CCW=5h (borra la calibracion) y despues CCW=3h (fija el cero).
// Cada paso se CONFIRMA observando el bit CAL de 0x2B0 (requiere la RX de
// FDCAN1 ya armada); devuelve HAL_ERROR si el sensor no refleja la nueva
// calibracion con angulo ~0 dentro del timeout. Bloqueante (~3 s): solo
// para el arranque, antes de armar el IWDG.
HAL_StatusTypeDef LWS_Calibrate(FDCAN_HandleTypeDef *hfdcan);

// Predicados de confirmacion (puros, testeables en host):
bool LWS_Cal_ResetConfirmado(const LWS_Data_t *d);  // CAL=0 tras CCW=5h
bool LWS_Cal_CeroConfirmado(const LWS_Data_t *d);   // CAL=1 y |angulo| <= LWS_CAL_TOL_DEG tras CCW=3h

// Obtener los últimos datos procesados
LWS_Data_t LWS_GetData(void);

// Imprimir los últimos datos por consola
void LWS_PrintData(void);

#endif