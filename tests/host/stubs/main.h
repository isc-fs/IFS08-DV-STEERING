/* Host-build stub. The real Core/Inc/main.h uses the include guard
 * __MAIN_H — we reuse it here so that any quoted `#include "main.h"`
 * resolved to the real header becomes a no-op once this stub has been
 * pre-included with -include. */
#ifndef __MAIN_H
#define __MAIN_H

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"

#endif /* __MAIN_H */
