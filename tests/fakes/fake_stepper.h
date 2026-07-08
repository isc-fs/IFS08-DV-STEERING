#ifndef FAKE_STEPPER_H
#define FAKE_STEPPER_H

#include <stdint.h>

/* Test-only controls for the fake_stepper.c test double of stepper.h,
 * used to isolate direccion_control.c / calibracion.c from the real
 * acceleration algorithm (which has its own dedicated test,
 * test_stepper.c). */
void Fake_Stepper_SetPosicion(int32_t pos);
void Fake_Stepper_SetMoviendose(uint8_t m);
int32_t Fake_Stepper_LastTarget(void);
void Fake_Stepper_Reset(void);

#endif
