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

#define RELE_DRIVER_Pin       1u
#define RELE_DRIVER_GPIO_Port GPIOB
#define LED_STATUS_Pin        2u
#define LED_STATUS_GPIO_Port  GPIOB
#define BTN_Pin               3u
#define BTN_GPIO_Port         GPIOB
#define NC_PB9_Pin            4u
#define NC_PB9_GPIO_Port      GPIOB
#define DIR_Pin               5u

extern TIM_HandleTypeDef htim3;

#endif
