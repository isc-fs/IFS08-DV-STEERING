#ifndef COMUNICACION_DIRECCION_H
#define COMUNICACION_DIRECCION_H

#include "main.h"

#define CAN_ID_MOTOR_CTRL   0x10
#define CAN_ID_ANGULO_CMD   0x20
#define CAN_ID_STATUS       0x2B1   /* STEERING -> uDV: estado del motor (8B) */

/* Bits del campo fault_bits en el frame 0x2B1 */
#define STEER_FAULT_STALL        0x01u
#define STEER_FAULT_LWS_INVALID  0x02u
#define STEER_FAULT_OVERTEMP     0x04u

typedef struct {
    uint8_t  motor_start;
    float    angulo_deseado;   // Lo guardamos como float para usarlo fácil en el código
} CAN_Sistema_t;

extern CAN_Sistema_t G_SistemaCAN;

/* --- Funciones para el EMISOR --- */
HAL_StatusTypeDef CAN_Send_MotorStart(FDCAN_HandleTypeDef *hfdcan, uint8_t state);
HAL_StatusTypeDef CAN_Send_DesiredAngle(FDCAN_HandleTypeDef *hfdcan, float angle);

/* 0x2B1 — Frame de estado para que la uDV publique /steering/status.
 *   byte[0]    motor_enabled (0/1)
 *   byte[1]    in_motion     (0/1)
 *   byte[2]    fault_bits    (STEER_FAULT_*)
 *   byte[3..6] current_position_steps  (int32 LE)
 *   byte[7]    reservado (0)                                            */
HAL_StatusTypeDef CAN_Send_Status(FDCAN_HandleTypeDef *hfdcan,
                                  uint8_t  motor_enabled,
                                  uint8_t  in_motion,
                                  uint8_t  fault_bits,
                                  int32_t  position_steps);

/* --- Funciones para el RECEPTOR --- */
void CAN_Process_IncomingFrame(uint32_t identifier, uint8_t *data);

#endif


/*

#include "comunicacion_direccion.h"

// Ejemplo de uso:
CAN_Send_MotorStart(&hfdcan1, 1);       // Arrancar
CAN_Send_DesiredAngle(&hfdcan1, 180);   // Ir a 180 grados


*/