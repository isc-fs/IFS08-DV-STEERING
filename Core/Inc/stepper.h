/* ============================================================
 *  Stepper driver — Austin (AccelStepper) trapezoidal profile
 * ============================================================ */
#ifndef STEPPER_H
#define STEPPER_H

#include <stdint.h>
#include "main.h"

extern TIM_HandleTypeDef htim3;

/* ── Tunables ────────────────────────────────────────────────
 *
 *  PSC=91, f_bus=192MHz → f_timer = 192MHz/92 = 2.086MHz
 *
 *  MAX_SPEED    : maximum speed in steps/sec.
 *                 Raise it until the motor starts losing steps,
 *                 then back off ~20%.
 *
 *  ACCELERATION : steps/sec^2 — how fast we ramp up to MAX_SPEED.
 *                 Lower it if the motor vibrates on the ramps.
 *
 *  Example with the values below:
 *    MAX_SPEED=5000, ACCELERATION=2000
 *    → takes 2.5 s to reach max speed
 *    → braking distance = 5000^2 / (2*2000) = 6250 steps
 * ──────────────────────────────────────────────────────────── */
#define STEPPER_F_TIMER      2086956.0f   /* 192MHz / (PSC+1=92) */
#define STEPPER_MAX_SPEED    320000.0f    /* steps/sec           */
#define STEPPER_ACCELERATION 300000.0f    /* steps/sec^2         */

/* ── Public API ────────────────────────────────────────────── */

/** Call ONCE in main() after MX_TIM3_Init(). */
void stepperInit(void);

/**
 * Move the motor to an absolute position in steps.
 * Safe to call continuously (control loop, sine sweep, etc.).
 * Accel / decel are handled automatically.
 *
 * @param targetPosition  destination position in steps (may be negative)
 */
void moveToPosition(int32_t targetPosition);

/**
 * Block until the motor reaches the destination.
 * Use only with step-wise moves, NOT inside continuous control loops.
 */
void waitForMotor(void);

/** Returns the current motor position in steps. */
int32_t stepperPosition(void);

/** Returns 1 if the motor is moving, 0 if stopped. */
uint8_t stepperIsMoving(void);

#endif /* STEPPER_H */
