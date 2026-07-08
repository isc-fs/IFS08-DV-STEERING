#ifndef COMUNICACION_DIRECCION_H
#define COMUNICACION_DIRECCION_H

#include "main.h"
#include <stdbool.h>

#define CAN_ID_MOTOR_CTRL              0x10
#define CAN_ID_ANGULO_CMD              0x20
#define CAN_ID_CAL_CMD                 0x30   // byte0: 1=iniciar calibracion, 2=abortar (ver calibracion.h)
#define CAN_ID_DV_DRIVING_DYNAMICS_1   0x500
#define CAN_ID_CAL_STATUS              0x510  // estado de calibracion (fase/error/centro/semirrango/limite)

#define ESTADO_MOTOR_OFF               0   // Motor no arrancado (motor_start=0)
#define ESTADO_MOTOR_ON                1   // Operando con normalidad
#define ESTADO_MOTOR_CALIBRANDO        2   // Modo calibracion de fin de carrera activo (la uDV NO debe mandar 0x10/0x20)
#define ESTADO_MOTOR_EMERGENCIA        (-1) // Corte absoluto: fallo grave, requiere reset fisico

// Valor del byte 0 en 0x10 que efectivamente arranca el motor. Cualquier otro
// valor (0, 2, o cualquier byte inesperado) se trata como orden de apagado
// limpio -- ver el gate de motor_start en main.c. Es una parada NO de
// emergencia: no llama a Apagar_Y_Parpadear_Para_Siempre(), no requiere reset
// fisico, y el motor puede volver a arrancarse mandando 0x10=1 de nuevo.
#define MOTOR_CMD_ON                   1

// Tiempo maximo sin recibir un comando (0x10 o 0x20) de la uDV antes de
// considerar el enlace de control caido. Con el motor en marcha, expirar
// este plazo dispara el corte absoluto (una uDV muerta NO debe dejar la
// direccion fija en el ultimo angulo).
// La uDV (IFS08-DV-uDV, can_task.cpp) emite el angulo 0x20 cada
// STEER_PING_INTERVAL_MS = 200 ms; se fija el timeout a 3x esa cadencia para
// tolerar jitter y hasta 2 frames perdidos sin cortar en falso.
#define CMD_TIMEOUT_MS                 600u

typedef struct {
    uint8_t  motor_start;
    float    angulo_deseado;   // Lo guardamos como float para usarlo fácil en el código
    // Ultimo comando 0x30 recibido, pendiente de consumir (el bucle de main
    // lo lee, lo gatea segun el estado y lo pone a 0). No refresca el
    // timeout de comando: la calibracion tiene su propio timeout.
    volatile uint8_t cal_cmd;
} CAN_Sistema_t;

extern CAN_Sistema_t G_SistemaCAN;

/* --- Funciones para el EMISOR --- */
HAL_StatusTypeDef CAN_Send_MotorStart(FDCAN_HandleTypeDef *hfdcan, uint8_t state);
HAL_StatusTypeDef CAN_Send_DesiredAngle(FDCAN_HandleTypeDef *hfdcan, float angle);
void CAN_Send_DrivingDynamics1(FDCAN_HandleTypeDef *hfdcan, float steer_actual, float steer_target, float steer_motor, int8_t estado_motor);

// Estado de la calibracion de fin de carrera (0x510, 8 bytes):
//   byte 0: fase (CalFase_t)   byte 1: error (CalError_t)
//   bytes 2-3: centro          int16 LE x0.1 deg
//   bytes 4-5: semirrango util int16 LE x0.1 deg
//   bytes 6-7: limite motor    int16 LE x0.1 deg
// Handshake del 0x30: si un comando llega pero el gate lo rechaza, la fase
// pasa a CAL_RECHAZADO (11) con el motivo en el byte error (CAL_ERR_RECHAZO_*).
// Asi el pit distingue "no llego el 0x30" (fase INACTIVA=0) de "recibido pero
// rechazado (motivo)". Ver calibracion.h.
void CAN_Send_CalStatus(FDCAN_HandleTypeDef *hfdcan, uint8_t fase, uint8_t error, float centro, float semirrango, float limite);

/* --- Funciones para el RECEPTOR --- */
// len = numero de bytes de datos del frame; minimo 1 byte para 0x10 y 0x20
// (un frame con DLC=0 se descarta). En 0x20, los bytes que falten hasta el
// int32 completo (len<4) se tratan como 0, no como error.
void CAN_Process_IncomingFrame(uint32_t identifier, uint8_t *data, uint8_t len);

// true si con el motor en marcha NO se recibe un comando de la uDV desde hace
// mas de CMD_TIMEOUT_MS. Devuelve false si aun no se ha recibido ninguno
// (ese caso lo cubre el arranque, no un timeout de perdida de enlace).
bool CAN_ComandoExpirado(void);

// Reinicia el reloj de vigencia del comando (usar tras completar el homing,
// para dar a la uDV una ventana completa antes de exigir el primer comando).
void CAN_MarcarComandoFresco(void);

#endif


/*

#include "comunicacion_direccion.h"

// Ejemplo de uso:
CAN_Send_MotorStart(&hfdcan1, 1);       // Arrancar
CAN_Send_DesiredAngle(&hfdcan1, 180);   // Ir a 180 grados


*/