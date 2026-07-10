#ifndef COMUNICACION_DIRECCION_H
#define COMUNICACION_DIRECCION_H

#include "main.h"
#include <stdbool.h>

// IDs de direccion en el bus compartido (FDCAN1 de la direccion == FDCAN3 de
// la uDV == FDCAN1 del AMI). Bloque 0x520-0x529, elegido DELIBERADAMENTE por
// encima de los frames del AMI (0x503 mission select, 0x50A ACK) para que la
// direccion pierda siempre el arbitraje CAN frente al AMI (ID mas bajo gana).
// Dentro del bloque, los comandos uDV->direccion (0x520-0x522) ganan a la
// telemetria direccion->uDV (0x528-0x529). Los IDs del sensor LWS (0x2B0
// estado, 0x7C0 config) los fija Bosch en hardware y no se pueden mover.
// Espejo uDV: IFS08-DV-uDV Core/Src/can_interface.cpp (CAN_ID_STEER_*) --
// cambiar aqui exige cambiar alli y flashear ambos a la vez.
#define CAN_ID_MOTOR_CTRL              0x520   // uDV->dir: byte0 motor_start
#define CAN_ID_ANGULO_CMD              0x521   // uDV->dir: int32 LE x100 deg
#define CAN_ID_CAL_CMD                 0x522   // uDV->dir: byte0 1=iniciar calibracion, 2=abortar (ver calibracion.h)
#define CAN_ID_DV_DRIVING_DYNAMICS_1   0x528   // dir->uDV: layout DV DrivingDynamics1 (antes 0x500)
#define CAN_ID_CAL_STATUS              0x529   // dir->uDV: estado de calibracion (fase/error/centro/semirrango/limite)

#define ESTADO_MOTOR_OFF               0   // Motor no arrancado (motor_start=0)
#define ESTADO_MOTOR_ON                1   // Operando con normalidad
#define ESTADO_MOTOR_CALIBRANDO        2   // Modo calibracion de fin de carrera activo (la uDV NO debe mandar 0x520/0x521)
#define ESTADO_MOTOR_EMERGENCIA        (-1) // Corte absoluto: fallo grave, requiere reset fisico

// Valor del byte 0 en 0x520 que efectivamente arranca el motor. Cualquier otro
// valor (0, 2, o cualquier byte inesperado) se trata como orden de apagado
// limpio -- ver el gate de motor_start en main.c. Es una parada NO de
// emergencia: no llama a Apagar_Y_Parpadear_Para_Siempre(), no requiere reset
// fisico, y el motor puede volver a arrancarse mandando 0x520=1 de nuevo.
#define MOTOR_CMD_ON                   1

// Tiempo maximo sin recibir un comando (0x520 o 0x521) de la uDV antes de
// considerar el enlace de control caido. Con el motor en marcha, expirar
// este plazo dispara el corte absoluto (una uDV muerta NO debe dejar la
// direccion fija en el ultimo angulo).
// La uDV (IFS08-DV-uDV, can_task.cpp) emite el angulo 0x521 cada
// STEER_PING_INTERVAL_MS = 200 ms; se fija el timeout a 3x esa cadencia para
// tolerar jitter y hasta 2 frames perdidos sin cortar en falso.
#define CMD_TIMEOUT_MS                 600u

// --- Sentido de la direccion (correccion de la inversion mecanica) ---
// El motor acciona la direccion a traves de un engranaje que invierte el
// sentido de giro: un angulo LOGICO (intuitivo) positivo = derecha, mandado
// tal cual, haria girar la rueda a la IZQUIERDA. Toda la pipeline (uDV,
// control, telemetria) habla el convenio LOGICO/intuitivo (positivo =
// derecha; verificado sign-transparent en la uDV y en el pipeline). La
// direccion es el UNICO nodo que conoce la inversion fisica y la corrige
// aqui, en la frontera CAN; nadie mas compensa.
//
//   Dominio LOGICO (L)   : comando 0x521 de la uDV, telemetria 0x528 (lo que
//                          ve el operador/dashboard). Positivo = derecha.
//   Dominio HARDWARE (H) : angulo_deseado interno, motor, LWS, homing,
//                          offset, divergencia, limites.  H = SENTIDO * L.
//
// +1 = motor cableado de forma que el comando ya gira intuitivamente.
// -1 = el hardware gira al reves; la direccion lo invierte. (coche actual,
//      verificado en banco: comando +derecha -> rueda a la izquierda)
#define SENTIDO_DIRECCION (-1)

// Conversion entre el dominio LOGICO (intuitivo, el de la uDV/pipeline) y el
// dominio HARDWARE (el del motor/LWS internos). Son involutivas: aplicarlas
// dos veces devuelve el valor original. Se usan SOLO en la frontera CAN
// (recepcion de 0x521 y empaquetado de 0x528); el bucle interno (homing,
// divergencia, limites) NO se toca y permanece integramente en H.
static inline float Logico_a_Hardware(float logico)   { return SENTIDO_DIRECCION * logico; }
static inline float Hardware_a_Logico(float hardware) { return SENTIDO_DIRECCION * hardware; }

typedef struct {
    uint8_t  motor_start;
    float    angulo_deseado;   // Lo guardamos como float para usarlo fácil en el código
    // Ultimo comando 0x522 recibido, pendiente de consumir (el bucle de main
    // lo lee, lo gatea segun el estado y lo pone a 0). No refresca el
    // timeout de comando: la calibracion tiene su propio timeout.
    volatile uint8_t cal_cmd;
} CAN_Sistema_t;

extern CAN_Sistema_t G_SistemaCAN;

/* --- Funciones para el EMISOR --- */
HAL_StatusTypeDef CAN_Send_MotorStart(FDCAN_HandleTypeDef *hfdcan, uint8_t state);
HAL_StatusTypeDef CAN_Send_DesiredAngle(FDCAN_HandleTypeDef *hfdcan, float angle);
// DrivingDynamics1 (0x528, dir->uDV, 8 bytes, 100 Hz):
//   byte 2: angulo LWS       byte 3: angulo objetivo   (int8 x0.5 deg)
//   byte 4: angulo motor     byte 5: estado motor (ESTADO_MOTOR_*)
//   byte 6: calibracion de arranque OK (1 = re-cero del LWS confirmado al
//           encender, 0 = fallo/aun no hecho). Ver CAN_Set_CalArranqueOk.
void CAN_Send_DrivingDynamics1(FDCAN_HandleTypeDef *hfdcan, float steer_actual, float steer_target, float steer_motor, int8_t estado_motor);

// Fija el flag de "calibracion de arranque OK" que se difunde en el byte 6
// del 0x528. Se llama una vez tras el re-cero del LWS en el arranque; el
// valor se emite de forma continua (100 Hz) para que la uDV lo tenga
// siempre vigente aunque arranque despues que la direccion.
void CAN_Set_CalArranqueOk(uint8_t ok);

// Estado de la calibracion de fin de carrera (0x529, 8 bytes):
//   byte 0: fase (CalFase_t)   byte 1: error (CalError_t)
//   bytes 2-3: centro          int16 LE x0.1 deg
//   bytes 4-5: semirrango util int16 LE x0.1 deg
//   bytes 6-7: limite motor    int16 LE x0.1 deg
void CAN_Send_CalStatus(FDCAN_HandleTypeDef *hfdcan, uint8_t fase, uint8_t error, float centro, float semirrango, float limite);

/* --- Funciones para el RECEPTOR --- */
// len = numero de bytes de datos del frame; minimo 1 byte para 0x520 y 0x521
// (un frame con DLC=0 se descarta). En 0x521, los bytes que falten hasta el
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