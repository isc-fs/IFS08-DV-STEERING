/* ============================================================
 *  Austin (AccelStepper) algorithm
 *  Eq. 13: cn = cn-1 - (2*cn-1)/(4*n+1)
 * ============================================================ */
#include "stepper.h"
#include <math.h>

/* ── Internal derived constants ────────────────────────────── */
#define _CMIN  (STEPPER_F_TIMER / STEPPER_MAX_SPEED)
#define _C0    (0.676f * sqrtf(2.0f / STEPPER_ACCELERATION) * STEPPER_F_TIMER)

/* ── Internal state ────────────────────────────────────────── */
static volatile int32_t  currentPos = 0;
static volatile int32_t  targetPos  = 0;
static volatile float    cn         = 0.0f;
static volatile int32_t  n          = 0;
static volatile int8_t   direction  = 1;
static volatile uint8_t  running    = 0;

/* ── Forward declaration ───────────────────────────────────── */
static float computeNewSpeed(void);

/* ============================================================
 *  Init
 * ============================================================ */
void stepperInit(void)
{
    /* ARPE=1: ARR updates apply at the end of the cycle, no glitches */
    htim3.Instance->CR1 |= TIM_CR1_ARPE;
}

/* ============================================================
 *  computeNewSpeed — heart of the Austin algorithm
 * ============================================================ */
static float computeNewSpeed(void)
{
    int32_t distanceTo  = targetPos - currentPos;
    float   speedAbs    = (cn > 0.0f) ? (STEPPER_F_TIMER / cn) : 0.0f;

    /* Steps required to brake from current speed (Eq. 16) */
    int32_t stepsToStop = (int32_t)((speedAbs * speedAbs)
                          / (2.0f * STEPPER_ACCELERATION));

    /* ── Reached destination ── */
    if (distanceTo == 0 && stepsToStop <= 1) {
        cn = 0.0f;
        n  = 0;
        return 0.0f;
    }

    if (distanceTo > 0) {
        if (n > 0) {
            if (stepsToStop >= distanceTo || direction == -1)
                n = -stepsToStop;
        } else if (n < 0) {
            if (stepsToStop < distanceTo && direction == 1)
                n = -n;
        }
        direction = 1;
    } else {
        if (n > 0) {
            if (stepsToStop >= -distanceTo || direction == 1)
                n = -stepsToStop;
        } else if (n < 0) {
            if (stepsToStop < -distanceTo && direction == -1)
                n = -n;
        }
        direction = -1;
    }

    /* ── Compute new cn (Eq. 13) ── */
    if (n == 0) {
        cn = _C0;
    } else {
        cn = cn - ((2.0f * cn) / ((4.0f * (float)n) + 1.0f));
        if (cn < _CMIN) cn = _CMIN;
    }
    n++;

    return cn;
}

/* ============================================================
 *  moveToPosition
 * ============================================================ */
void moveToPosition(int32_t targetPosition)
{
    if (targetPos == targetPosition) return;

    __disable_irq();
    targetPos = targetPosition;

    if (!running) {
        /* Motor stopped: compute first interval and start */
        float newCn = computeNewSpeed();

        if (newCn <= 0.0f) {
            __enable_irq();
            return;
        }

        uint32_t arr = (uint32_t)newCn;

        HAL_GPIO_WritePin(GPIOB, DIR_Pin,
                          (direction > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, arr / 2u);
        htim3.Instance->EGR = TIM_EGR_UG;

        HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
        HAL_TIM_Base_Start_IT(&htim3);
        running = 1;
    }
    /* If already running, the ISR will recompute on the next step */

    __enable_irq();
}

/* ============================================================
 *  waitForMotor  (use only for step-wise moves)
 * ============================================================ */
void waitForMotor(void)
{
    while (running) __WFI();
}

/* ============================================================
 *  Getters
 * ============================================================ */
int32_t stepperPosition(void)   { return currentPos; }
uint8_t stepperIsMoving(void)   { return running;    }

/* ============================================================
 *  ISR — called by HAL from stm32h7xx_it.c
 * ============================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM3) return;

    /* Execute the step */
    currentPos += direction;
    HAL_GPIO_WritePin(GPIOB, DIR_Pin,
                      (direction > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* Compute next interval */
    float newCn = computeNewSpeed();

    if (newCn <= 0.0f) {
        running = 0;
        HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
        HAL_TIM_Base_Stop_IT(&htim3);
        return;
    }

    uint32_t arr = (uint32_t)newCn;
    __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, arr / 2u);
}
