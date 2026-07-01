#include "stepper.h"
#include "hal_fakes.h"
#include "test_framework.h"

/* Declared in stepper.c but not exposed via stepper.h (it's wired up as
 * the TIM3 ISR by HAL, not called directly in production code). */
extern void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

TIM_TypeDef fake_tim3_regs;
TIM_HandleTypeDef htim3 = {.Instance = &fake_tim3_regs};

#define MAX_ISR_TICKS 200000

/* Each simulated ISR tick advances _currentPos by exactly one step, so
 * this also asserts the trajectory never leaves [bound_lo, bound_hi]
 * (i.e. no overshoot past either endpoint of the move). */
static int run_to_stop(int32_t bound_lo, int32_t bound_hi) {
    int ticks = 0;
    while (Stepper_Moviendose() && ticks < MAX_ISR_TICKS) {
        HAL_TIM_PeriodElapsedCallback(&htim3);
        int32_t pos = Stepper_Posicion();
        TEST_CHECK(pos >= bound_lo && pos <= bound_hi);
        ticks++;
    }
    return ticks;
}

/*
 * stepper.c keeps _currentPos/_targetPos/_running etc. as file-scope
 * statics with no reset hook, so these scenarios are a single continuous
 * narrative and must run in this exact order within one process.
 */

static void test_01_initial_state_is_idle(void) {
    TEST_CHECK(Stepper_Posicion() == 0);
    TEST_CHECK(Stepper_Moviendose() == 0);
}

static void test_02_init_sets_arpe_bit(void) {
    Stepper_Init();
    TEST_CHECK((fake_tim3_regs.CR1 & TIM_CR1_ARPE) != 0);
}

static void test_03_positive_move_reaches_target_without_overshoot(void) {
    Ir_a_Posicion(1000);
    TEST_CHECK(Stepper_Moviendose() == 1);
    TEST_CHECK(Fake_GPIO_ReadLast(GPIOB, DIR_Pin) == GPIO_PIN_SET);

    int ticks = run_to_stop(0, 1000);
    TEST_CHECK(ticks == 1000);
    TEST_CHECK(Stepper_Posicion() == 1000);
    TEST_CHECK(Stepper_Moviendose() == 0);
}

static void test_04_negative_move_reaches_target_without_overshoot(void) {
    Ir_a_Posicion(-500);
    TEST_CHECK(Stepper_Moviendose() == 1);
    TEST_CHECK(Fake_GPIO_ReadLast(GPIOB, DIR_Pin) == GPIO_PIN_RESET);

    int ticks = run_to_stop(-500, 1000);
    TEST_CHECK(ticks == 1500);
    TEST_CHECK(Stepper_Posicion() == -500);
    TEST_CHECK(Stepper_Moviendose() == 0);
}

static void test_05_same_target_is_a_noop(void) {
    Ir_a_Posicion(-500);
    TEST_CHECK(Stepper_Moviendose() == 0);
    TEST_CHECK(Stepper_Posicion() == -500);
}

static void test_06_midflight_retarget_reverses_without_overshoot(void) {
    Ir_a_Posicion(4000); /* direction +1, target far away */
    TEST_CHECK(Stepper_Moviendose() == 1);

    for (int i = 0; i < 50 && Stepper_Moviendose(); i++) {
        HAL_TIM_PeriodElapsedCallback(&htim3);
    }
    TEST_CHECK(Stepper_Posicion() > -500); /* made some positive progress */

    Ir_a_Posicion(-1000); /* now behind current position: forces a reversal */

    int ticks = run_to_stop(-1005, 4005);
    TEST_CHECK(ticks > 0 && ticks < MAX_ISR_TICKS);
    TEST_CHECK(Stepper_Posicion() == -1000);
    TEST_CHECK(Stepper_Moviendose() == 0);
}

TEST_MAIN_BEGIN()
    TEST_RUN(test_01_initial_state_is_idle);
    TEST_RUN(test_02_init_sets_arpe_bit);
    TEST_RUN(test_03_positive_move_reaches_target_without_overshoot);
    TEST_RUN(test_04_negative_move_reaches_target_without_overshoot);
    TEST_RUN(test_05_same_target_is_a_noop);
    TEST_RUN(test_06_midflight_retarget_reverses_without_overshoot);
TEST_MAIN_END()
