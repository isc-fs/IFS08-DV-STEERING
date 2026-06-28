/* Host-build stub for the STM32 HAL. Only declares the bare minimum
 * that the user-code .c files reference symbolically. The tested
 * functions (lwsProcessFrame, canProcessIncomingFrame, lwsGetData)
 * do not actually call any HAL routine — but the same translation
 * units also contain TX helpers that do, so the symbols still need
 * to resolve at link time. The stubs are static-inline so each TU
 * gets its own copy and no implementation file is required. */
#pragma once

#include <stdint.h>

typedef enum {
    HAL_OK      = 0,
    HAL_ERROR   = 1,
    HAL_BUSY    = 2,
    HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

static inline void HAL_Delay(uint32_t ms) { (void)ms; }
