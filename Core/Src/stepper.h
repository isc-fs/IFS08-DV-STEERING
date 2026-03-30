#ifndef STEPPER_H
#define STEPPER_H

#include "main.h"

// Ajusta según tu hardware
#define DIR_PIN       GPIO_DIR
#define DIR_PORT      GPIOB

typedef enum {
    STEPPER_FORWARD  = GPIO_PIN_SET,
    STEPPER_BACKWARD = GPIO_PIN_RESET
} StepperDir;

void Stepper_Move(TIM_HandleTypeDef *htim, uint32_t channel,
                  StepperDir dir, uint32_t steps);
void Stepper_Stop(TIM_HandleTypeDef *htim, uint32_t channel);
uint8_t Stepper_IsBusy(void);

// Llama a esta función dentro de HAL_TIM_PWM_PulseFinishedCallback
void Stepper_StepCallback(TIM_HandleTypeDef *htim);

#endif