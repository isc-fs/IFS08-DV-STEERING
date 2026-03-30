#include "stepper.h"

static volatile uint32_t _stepsRemaining = 0;
static TIM_HandleTypeDef *_htim = NULL;
static uint32_t _channel = 0;

void Stepper_Move(TIM_HandleTypeDef *htim, uint32_t channel,
                  StepperDir dir, uint32_t steps)
{
    if (steps == 0) return;

    // 1. Dirección
    HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, (GPIO_PinState)dir);

    // Pequeño delay para que el driver registre el cambio de dirección
    HAL_Delay(1);

    // 2. Guardar estado
    _htim          = htim;
    _channel       = channel;
    _stepsRemaining = steps;

    // 3. Arrancar PWM con interrupción por cada pulso completado
    HAL_TIM_PWM_Start_IT(htim, channel);
}

void Stepper_Stop(TIM_HandleTypeDef *htim, uint32_t channel)
{
    HAL_TIM_PWM_Stop_IT(htim, channel);
    _stepsRemaining = 0;
}

uint8_t Stepper_IsBusy(void)
{
    return (_stepsRemaining > 0) ? 1 : 0;
}

// Llama desde el callback de HAL en main.c
void Stepper_StepCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != _htim->Instance) return;

    if (_stepsRemaining > 0)
    {
        _stepsRemaining--;
        if (_stepsRemaining == 0)
        {
            Stepper_Stop(_htim, _channel);
        }
    }
}