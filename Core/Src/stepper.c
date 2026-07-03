/* ============================================================
 *  Algoritmo basado en Austin (AccelStepper)
 *  Ecuación 13: cn = cn-1 - (2*cn-1)/(4*n+1)
 * ============================================================ */
#include "stepper.h"
#include <math.h>

/* ── Derivados internos ─────────────────────────────────────*/
#define _CMIN  (STEPPER_F_TIMER / STEPPER_MAX_SPEED)
#define _C0    (0.676f * sqrtf(2.0f / STEPPER_ACCELERATION) * STEPPER_F_TIMER)

/* ── Estado interno ─────────────────────────────────────────*/
static volatile int32_t  _currentPos = 0;
static volatile int32_t  _targetPos  = 0;
static volatile float    _cn         = 0.0f;
static volatile int32_t  _n          = 0;
static volatile int8_t   _direction  = 1;
static volatile uint8_t  _running    = 0;

/* ── Forward declaration ────────────────────────────────────*/
static float _computeNewSpeed(void);

/* ============================================================
 *  Init
 * ============================================================ */
void Stepper_Init(void)
{
    /* ARPE=1: cambios de ARR se aplican al final del ciclo → sin glitches */
    htim3.Instance->CR1 |= TIM_CR1_ARPE;
}

/* ============================================================
 *  computeNewSpeed – corazón del algoritmo de Austin
 * ============================================================ */
static float _computeNewSpeed(void)
{
    int32_t distanceTo  = _targetPos - _currentPos;
    float   speed_abs   = (_cn > 0.0f) ? (STEPPER_F_TIMER / _cn) : 0.0f;

    /* Pasos necesarios para frenar desde la velocidad actual (Ec. 16) */
    int32_t stepsToStop = (int32_t)((speed_abs * speed_abs)
                          / (2.0f * STEPPER_ACCELERATION));

    /* ── Llegamos al destino ── */
    if (distanceTo == 0 && stepsToStop <= 1) {
        _cn = 0.0f;
        _n  = 0;
        return 0.0f;
    }

    if (distanceTo > 0) {
        if (_n > 0) {
            if (stepsToStop >= distanceTo || _direction == -1)
                _n = -stepsToStop;
        } else if (_n < 0) {
            if (stepsToStop < distanceTo && _direction == 1)
                _n = -_n;
        }
        _direction = 1;
    } else {
        if (_n > 0) {
            if (stepsToStop >= -distanceTo || _direction == 1)
                _n = -stepsToStop;
        } else if (_n < 0) {
            if (stepsToStop < -distanceTo && _direction == -1)
                _n = -_n;
        }
        _direction = -1;
    }

    /* ── Calcular nuevo cn (Ec. 13) ── */
    if (_n == 0) {
        _cn = _C0;
    } else {
        _cn = _cn - ((2.0f * _cn) / ((4.0f * (float)_n) + 1.0f));
        if (_cn < _CMIN) _cn = _CMIN;
    }
    _n++;

    return _cn;
}

/* ============================================================
 *  Ir_a_Posicion
 * ============================================================ */
void Ir_a_Posicion(int32_t posicion_objetivo)
{
    if (_targetPos == posicion_objetivo) return;

    __disable_irq();
    _targetPos = posicion_objetivo;

    if (!_running) {
        /* Motor parado: calcular primer intervalo y arrancar */
        float nuevo_cn = _computeNewSpeed();

        if (nuevo_cn <= 0.0f) {
            __enable_irq();
            return;
        }

        uint32_t arr = (uint32_t)nuevo_cn;

        HAL_GPIO_WritePin(GPIOB, DIR_Pin,
                          (_direction > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, arr / 2u);
        htim3.Instance->EGR = TIM_EGR_UG;

        HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
        HAL_TIM_Base_Start_IT(&htim3);
        _running = 1;
    }
    /* Si ya está en marcha, la ISR recalcula en el próximo paso */

    __enable_irq();
}

/* ============================================================
 *  Stepper_Stop – parada inmediata del motor y de la ISR
 *  Detiene TIM3 (deja de generar pulsos STEP), limpia el estado
 *  de movimiento y ancla _targetPos a la posicion actual para que
 *  la ISR no siga avanzando _currentPos. Usar en el corte de
 *  emergencia y al desactivar el motor.
 * ============================================================ */
void Stepper_Stop(void)
{
    __disable_irq();
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
    HAL_TIM_Base_Stop_IT(&htim3);
    _running   = 0;
    _cn        = 0.0f;
    _n         = 0;
    _targetPos = _currentPos;
    __enable_irq();
}

/* ============================================================
 *  Stepper_ResetPos – pone a cero la referencia de posicion
 *  Usar al iniciar un homing para que "0 pasos" sea la posicion
 *  fisica actual (asi el homing funciona igual en el primer
 *  arranque y en los re-arranques posteriores).
 * ============================================================ */
void Stepper_ResetPos(void)
{
    __disable_irq();
    _currentPos = 0;
    _targetPos  = 0;
    __enable_irq();
}

/* ============================================================
 *  Esperar_Motor  (solo para uso con escalones)
 * ============================================================ */
void Esperar_Motor(void)
{
    while (_running) __WFI();
}

/* ============================================================
 *  Getters
 * ============================================================ */
int32_t Stepper_Posicion(void)   { return _currentPos; }
uint8_t Stepper_Moviendose(void) { return _running;    }

/* ============================================================
 *  ISR – llamada por HAL desde stm32h7xx_it.c
 * ============================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM3) return;

    /* Ejecutar el paso */
    _currentPos += _direction;
    HAL_GPIO_WritePin(GPIOB, DIR_Pin,
                      (_direction > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* Calcular siguiente intervalo */
    float nuevo_cn = _computeNewSpeed();

    if (nuevo_cn <= 0.0f) {
        _running = 0;
        HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
        HAL_TIM_Base_Stop_IT(&htim3);
        return;
    }

    uint32_t arr = (uint32_t)nuevo_cn;
    __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, arr / 2u);
}