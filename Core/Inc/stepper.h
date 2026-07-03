/* ============================================================
 *  Algoritmo basado en Austin (AccelStepper)
 * ============================================================ */
#ifndef STEPPER_H
#define STEPPER_H

#include <stdint.h>
#include "main.h"

extern TIM_HandleTypeDef htim3;

/* ── Parámetros – ajusta según tu sistema ─────────────────────
 *
 *  PSC=91, f_bus=192MHz → f_timer = 192MHz/92 = 2.086MHz
 *
 *  MAX_SPEED    : velocidad máxima en pasos/seg
 *                 Sube hasta que el motor pierda pasos, luego baja un 20%
 *
 *  ACCELERATION : pasos/seg² — cuánto tarda en llegar a MAX_SPEED
 *                 Baja si el motor vibra en las rampas
 *
 *  Ejemplo con tus valores:
 *    MAX_SPEED=5000, ACCELERATION=2000
 *    → tarda 2.5 seg en llegar a velocidad máxima
 *    → distancia de frenado = 5000²/(2×2000) = 6250 pasos
 * ──────────────────────────────────────────────────────────── */
#define STEPPER_F_TIMER      2086956.0f   /* 192MHz / (PSC+1=92)  */
#define STEPPER_MAX_SPEED    320000.0f      /* pasos/seg            */
#define STEPPER_ACCELERATION 300000.0f      /* pasos/seg²           */

/* ── API pública ─────────────────────────────────────────────*/

/**
 * Llamar UNA VEZ en main() después de MX_TIM3_Init().
 */
void Stepper_Init(void);

/**
 * Mover el motor a una posición absoluta en pasos.
 * Se puede llamar continuamente (bucle de control, señal senoidal, etc.)
 * El motor acelera/frena automáticamente.
 *
 * @param posicion_objetivo  Posición destino en pasos (puede ser negativa)
 */
void Ir_a_Posicion(int32_t posicion_objetivo);

/**
 * Parada inmediata: detiene TIM3 y la generacion de pulsos STEP,
 * limpia el estado de movimiento y fija el objetivo a la posicion
 * actual. Usar en el corte de emergencia y al apagar el motor.
 */
void Stepper_Stop(void);

/**
 * Pone a cero la posicion actual y el objetivo. Usar al iniciar un
 * homing para referir el centrado a la posicion fisica actual.
 */
void Stepper_ResetPos(void);

/**
 * Bloquea hasta que el motor llega al destino.
 * Usar solo con escalones, NO en bucles de control continuo.
 */
void Esperar_Motor(void);

/**
 * Devuelve la posición actual del motor en pasos.
 */
int32_t Stepper_Posicion(void);

/**
 * Devuelve 1 si el motor está en movimiento, 0 si está parado.
 */
uint8_t Stepper_Moviendose(void);

#endif /* STEPPER_H */