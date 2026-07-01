#include "stepper.h"
#include "fake_stepper.h"

static int32_t s_position = 0;
static int32_t s_last_target = 0;

void Stepper_Init(void) {}

void Ir_a_Posicion(int32_t posicion_objetivo) { s_last_target = posicion_objetivo; }

void Esperar_Motor(void) {}

int32_t Stepper_Posicion(void) { return s_position; }

uint8_t Stepper_Moviendose(void) { return 0; }

void Fake_Stepper_SetPosicion(int32_t pos) { s_position = pos; }

int32_t Fake_Stepper_LastTarget(void) { return s_last_target; }

void Fake_Stepper_Reset(void) {
    s_position = 0;
    s_last_target = 0;
}
