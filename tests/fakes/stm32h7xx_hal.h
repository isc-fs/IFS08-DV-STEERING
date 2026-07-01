#ifndef FAKE_STM32H7XX_HAL_H
#define FAKE_STM32H7XX_HAL_H

/*
 * Minimal host-side stand-in for the ST HAL, just enough surface for
 * stepper.c / lws_sensor.c / comunicacion_direccion.c / direccion_control.c
 * to compile and link natively for the test suite in tests/. Not used by
 * the ARM firmware build (see CMakeLists.txt at repo root), which links
 * the real Drivers/STM32H7xx_HAL_Driver instead.
 */

#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;

typedef struct { int _unused; } GPIO_TypeDef;

typedef struct {
    uint32_t CR1;
    uint32_t ARR;
    uint32_t CCR1;
    uint32_t EGR;
} TIM_TypeDef;

typedef struct {
    TIM_TypeDef *Instance;
} TIM_HandleTypeDef;

#define TIM_CR1_ARPE  (1u << 7)
#define TIM_EGR_UG    (1u << 0)
#define TIM_CHANNEL_1 0u

/* stepper.c's ISR guards on `htim->Instance != TIM3`; TIM3 has to be the
 * same object test_stepper.c points htim3.Instance at, not an arbitrary
 * fixed address, or the identity check would never match. */
extern TIM_TypeDef fake_tim3_regs;
#define TIM3 (&fake_tim3_regs)

#define __HAL_TIM_SET_AUTORELOAD(htim, val)   ((htim)->Instance->ARR = (uint32_t)(val))
#define __HAL_TIM_SET_COMPARE(htim, ch, val)  ((htim)->Instance->CCR1 = (uint32_t)(val))

static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
static inline void __WFI(void) {}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);

void HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
void HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t channel);
void HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim);
void HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *htim);

#endif
