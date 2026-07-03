#ifndef HAL_FAKES_H
#define HAL_FAKES_H

#include "main.h"

/* Last-known-state tracking per (port,pin): production code only ever
 * needs to assert on the current output level of a handful of pins, and
 * a bounded append-log would silently drop writes once full (this bit a
 * stepper test that toggles DIR_Pin on every one of ~1000 ISR ticks). */
GPIO_PinState Fake_GPIO_ReadLast(GPIO_TypeDef *port, uint16_t pin);

/* --- CAN tx capture ---------------------------------------------------
 * Only the most recent HAL_FDCAN_AddMessageToTxFifoQ call is kept in full;
 * fake_can_tx_count tracks how many calls happened since the last reset. */
typedef struct {
    uint32_t identifier;
    uint32_t data_length;
    uint8_t data[8];
} Fake_CanTx_t;

extern Fake_CanTx_t fake_can_tx_last;
extern int fake_can_tx_count;

/* --- HAL_GetTick control ---------------------------------------------- */
void Fake_HAL_SetTick(uint32_t ms);
void Fake_HAL_AdvanceTick(uint32_t delta_ms);
/* Auto-avance del tick en cada llamada a HAL_GetTick (0 = desactivado, por
 * defecto). Necesario para que las esperas activas por tick de las rutinas de
 * arranque (p. ej. LWS_Calibrate) terminen bajo test. */
void Fake_HAL_SetAutoAdvance(uint32_t delta);

/* Clears all captured state and resets the fake tick to 0. */
void Fake_HAL_Reset(void);

#endif
