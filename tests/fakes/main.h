#ifndef FAKE_MAIN_H
#define FAKE_MAIN_H

/*
 * Stand-in for the CubeMX-generated Core/Inc/main.h, exposing only the
 * pin/handle names that production code under test actually references.
 */

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"

#define GPIOB ((GPIO_TypeDef *)1)
#define GPIOD ((GPIO_TypeDef *)2)

#define D3_Pin  1u
#define D4_Pin  2u
#define D5_Pin  3u
#define D6_Pin  4u
#define DIR_Pin 5u

extern TIM_HandleTypeDef htim3;

#endif
