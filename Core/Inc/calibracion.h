#ifndef CALIBRACION_H
#define CALIBRACION_H

#include <stdbool.h>
#include <stdint.h>

/* ============================================================
 * Calibracion de fin de carrera de la direccion (coche elevado)
 * ============================================================
 *
 * Procedimiento MANUAL (el motor NUNCA busca los topes por si mismo, para
 * no meter el par de bloqueo del paso a paso x REDUCTORA en los extremos
 * mecanicos de la cremallera):
 *
 *   1. La uDV (o un portatil en el bus) manda 0x30 byte0=1 con el motor
 *      inactivo. El driver queda deshabilitado (D6 bajo): el volante gira
 *      libre.
 *   2. El operario lleva el volante a un tope y lo mantiene ~2 s: el LWS
 *      estable captura el extremo (parpadeo/printf de confirmacion).
 *   3. Igual hacia el tope contrario.
 *   4. Se valida (semirrango util en banda plausible, centro ~0), se
 *      persiste en flash (sector 7) y se derivan los limites de runtime.
 *   5. El operario devuelve el volante cerca del centro; el motor se
 *      habilita, homa, y hace un barrido lento de verificacion hasta
 *      +/-limite (NUNCA toca los topes) vigilando la divergencia
 *      motor/LWS. Exito -> motor apagado, calibracion activa.
 *
 * Todo el modo es no bloqueante: main.c llama Cal_Tick() en cada
 * iteracion mientras Cal_Activa(). Abortable con 0x30 byte0=2 y con
 * timeout global. El progreso se difunde en el frame 0x510.
 */

/* Comandos aceptados en 0x30 byte0 (ver comunicacion_direccion.h) */
#define CAL_CMD_INICIAR 1
#define CAL_CMD_ABORTAR 2

/* --- Parametros del procedimiento (ajustar en banco) ------------------- */
#define CAL_ANGULO_MIN_EXTREMO 30.0f   /* un tope debe superar esto en |deg| (evita capturar cerca del centro) */
#define CAL_ESTABLE_TOL        0.5f    /* deg: banda de estabilidad para dar un angulo por mantenido */
#define CAL_ESTABLE_MS         2000u   /* ms manteniendo el tope para capturarlo */
#define CAL_SEMIRRANGO_MIN     40.0f   /* banda de plausibilidad del semirrango util (deg) */
#define CAL_SEMIRRANGO_MAX     120.0f
#define CAL_CENTRO_MAX         10.0f   /* |centro| maximo: mas indica cero del LWS desviado -> recalibrar LWS (D3) */
#define CAL_CENTRO_VOLVER      15.0f   /* |deg| al que debe volver el volante antes del barrido motorizado */
#define CAL_CENTRO_VOLVER_MS   1000u
#define CAL_TIMEOUT_MS         180000u /* timeout global del modo calibracion (3 min) */
#define CAL_VERIF_HOLD_MS      2000u   /* pausa en cada punto del barrido: deja madurar el detector de divergencia (DIVERGENCIA_TIEMPO_MS) */
#define CAL_VERIF_TIMEOUT_MS   15000u  /* timeout por tramo del barrido */

/* Margenes restados al semirrango util para derivar los limites de runtime
 * (equivalen a los 60/65/70 actuales con un semirrango de ~70 deg). */
#define CAL_MARGEN_MOTOR       10.0f
#define CAL_MARGEN_RECENTRADO  5.0f
#define CAL_MARGEN_EMERGENCIA  2.0f

/* Fases (byte 0 del frame 0x510) */
typedef enum {
  CAL_INACTIVA      = 0,
  CAL_EXTREMO_A     = 1,   /* esperando el primer tope mantenido (cualquier lado) */
  CAL_EXTREMO_B     = 2,   /* esperando el tope del lado contrario */
  CAL_VOLVER_CENTRO = 3,   /* volante debe volver cerca del centro (motor aun apagado) */
  CAL_MOTOR_SETTLE  = 4,   /* driver habilitado, asentamiento */
  CAL_HOMING        = 5,   /* motor cancelando el angulo del volante */
  CAL_BARRIDO_POS   = 6,   /* barrido de verificacion a +limite */
  CAL_BARRIDO_NEG   = 7,   /* barrido a -limite */
  CAL_BARRIDO_CERO  = 8,   /* vuelta a 0 */
  CAL_OK            = 9,   /* terminal: exito (el modo ya no esta activo) */
  CAL_FALLO         = 10,  /* terminal: una calibracion arranco y luego fallo, ver CalError_t */
  CAL_RECHAZADO     = 11   /* un 0x30 llego pero NO se acepto (nunca arranco); ver CalError_t.
                            * Distingue en 0x510 "no llego" (fase INACTIVA) de
                            * "recibido pero rechazado (motivo)". */
} CalFase_t;

/* Codigos de error (byte 1 del frame 0x510) */
typedef enum {
  CAL_ERR_NINGUNO     = 0,
  CAL_ERR_LWS         = 1,   /* LWS caido/no sano en una fase motorizada */
  CAL_ERR_TIMEOUT     = 2,   /* timeout global, de homing o de tramo de barrido */
  CAL_ERR_RANGO       = 3,   /* semirrango util fuera de [CAL_SEMIRRANGO_MIN, MAX] */
  CAL_ERR_CENTRO      = 4,   /* |centro| > CAL_CENTRO_MAX: cero del LWS desviado */
  CAL_ERR_FLASH       = 5,   /* fallo al persistir en flash */
  CAL_ERR_DIVERGENCIA = 6,   /* divergencia motor/LWS durante el barrido */
  CAL_ERR_ABORTADO    = 7,   /* abortada por 0x30=2 */
  CAL_ERR_EMERGENCIA  = 8,   /* angulo de emergencia excedido durante el barrido */
  /* Motivos de rechazo de un 0x30 (acompanan a CAL_RECHAZADO): el comando se
   * recibio por CAN pero el gate de main.c no lo acepto. Que la fase pase a
   * CAL_RECHAZADO ya prueba que el 0x30 llego a FDCAN1 RX. */
  CAL_ERR_RECHAZO_MOTOR  = 9,  /* motor_start == ON (operacion y calibracion son excluyentes) */
  CAL_ERR_RECHAZO_ESTADO = 10, /* la FSM de direccion no estaba en DIR_INACTIVO */
  CAL_ERR_RECHAZO_OCUPADO = 11,/* ya habia una calibracion en curso (INICIAR duplicado) */
  CAL_ERR_RECHAZO_CMD    = 12  /* 0x30 con un byte0 que no es INICIAR(1) ni ABORTAR(2) */
} CalError_t;

/* --- API (llamar desde main.c) ----------------------------------------- */
void Cal_Init(void);              /* en el arranque: carga flash y aplica limites si hay registro valido */
void Cal_Iniciar(uint32_t now);   /* entrar en modo calibracion (main gatea: DIR_INACTIVO y motor_start off) */
void Cal_Abortar(void);

/* Anota en 0x510 que un 0x30 se recibio pero el gate de main.c lo rechazo:
 * deja fase=CAL_RECHAZADO + error=motivo para que el pit lo vea (vs "no llego",
 * que deja la fase en INACTIVA). No-op si hay una calibracion en curso: en ese
 * caso la fase viva (1-8) ya explica el rechazo y no debe pisarse. */
void Cal_RegistrarRechazo(CalError_t motivo);
bool Cal_Activa(void);
void Cal_Tick(uint32_t now);      /* una vez por iteracion del bucle mientras Cal_Activa() */

/* Para el frame de estado 0x510 y diagnostico */
CalFase_t  Cal_Fase(void);
CalError_t Cal_Error(void);
float      Cal_Centro(void);          /* (extremo_pos + extremo_neg)/2, 0 si no calibrada */
float      Cal_SemirrangoUtil(void);  /* min(extremo_pos, -extremo_neg), 0 si no calibrada */
bool       Cal_Calibrada(void);       /* hay calibracion valida aplicada (de flash o recien hecha) */

/* --- Registro persistente (32 bytes = 1 palabra de flash del H733) ------ */
typedef struct {
  uint32_t magic;        /* CAL_MAGIC */
  float    extremo_pos;  /* tope positivo medido por el LWS (deg) */
  float    extremo_neg;  /* tope negativo (deg, < 0) */
  uint32_t crc;          /* Cal_Checksum() sobre los campos anteriores */
  uint8_t  relleno[16];  /* hasta 32 bytes exactos; se escribe a 0 */
} Cal_Persist_t;

#define CAL_MAGIC 0x314C4143u   /* "CAL1" en memoria (LE) */

_Static_assert(sizeof(Cal_Persist_t) == 32, "Cal_Persist_t debe ocupar exactamente una palabra de flash (32 B)");

/* Validacion pura del registro (magic + checksum): usada por la carga de
 * flash y testeable en host. */
uint32_t Cal_Checksum(const Cal_Persist_t *r);
bool     Cal_RegistroValido(const Cal_Persist_t *r);

#endif
