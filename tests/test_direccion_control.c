#include "direccion_control.h"
#include "lws_sensor.h"
#include "fake_stepper.h"
#include "hal_fakes.h"
#include "test_framework.h"

#define LWS_CAN_ID_STATUS 0x2B0

static const float STEPS_PER_DEG = (STEPS_POR_REVOLUCION * REDUCTORA) / 360.0f;

static void reset_state(void) {
    Fake_HAL_Reset();
    Fake_Stepper_Reset();
    offset = 0.0f;
    arrancado = false;
}

/* Injects an LWS reading via the real parser (bytes 0-1 = angle*10 LE,
 * byte 3 bit0=ok bit1=calibrated). */
static void set_lws(float angle_deg, uint8_t calibrated) {
    int16_t raw = (int16_t)(angle_deg * 10.0f);
    uint8_t data[4];
    data[0] = (uint8_t)(raw & 0xFF);
    data[1] = (uint8_t)((raw >> 8) & 0xFF);
    data[2] = 0xFF; /* speed: don't care, marked invalid */
    data[3] = (uint8_t)(0x01 | ((calibrated & 0x01) << 1));
    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
}

static void set_lws_invalid_angle(uint8_t calibrated) {
    uint8_t data[4];
    data[0] = 0xFF; /* 0x7FFF sentinel LE */
    data[1] = 0x7F;
    data[2] = 0xFF;
    data[3] = (uint8_t)(0x01 | ((calibrated & 0x01) << 1));
    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
}

static void test_ir_a_grados_clamps_positive(void) {
    reset_state();
    Ir_a_Grados(200.0f);
    int32_t expected = (int32_t)(((float)ANGULO_LIMITE_MOTOR) * STEPS_PER_DEG);
    TEST_CHECK(Fake_Stepper_LastTarget() == expected);
}

static void test_ir_a_grados_clamps_negative(void) {
    reset_state();
    Ir_a_Grados(-500.0f);
    int32_t expected = (int32_t)((-(float)ANGULO_LIMITE_MOTOR) * STEPS_PER_DEG);
    TEST_CHECK(Fake_Stepper_LastTarget() == expected);
}

static void test_ir_a_grados_within_limit_not_clamped(void) {
    reset_state();
    Ir_a_Grados(30.0f);
    int32_t expected = (int32_t)(30.0f * STEPS_PER_DEG);
    TEST_CHECK(Fake_Stepper_LastTarget() == expected);
}

static void test_ir_a_grados_applies_offset(void) {
    reset_state();
    offset = 5.0f;
    Ir_a_Grados(10.0f);
    int32_t expected = (int32_t)(15.0f * STEPS_PER_DEG);
    TEST_CHECK(Fake_Stepper_LastTarget() == expected);
}

static void test_ckear_angulo_max_triggers_above_emergencia(void) {
    reset_state();
    set_lws(75.0f, 1);
    TEST_CHECK(ckear_angulo_max() == true);
    /* Nivel de corte del rele, que depende del cableado (RELE_CORTA_AL_ENERGIZAR). */
#if RELE_CORTA_AL_ENERGIZAR
    TEST_CHECK(Fake_GPIO_ReadLast(GPIOB, RELE_DRIVER_Pin) == GPIO_PIN_SET);
#else
    TEST_CHECK(Fake_GPIO_ReadLast(GPIOB, RELE_DRIVER_Pin) == GPIO_PIN_RESET);
#endif
}

static void test_ckear_angulo_max_false_within_limit(void) {
    reset_state();
    set_lws(70.0f, 1); /* boundary: strictly greater required */
    TEST_CHECK(ckear_angulo_max() == false);

    set_lws(65.0f, 1);
    TEST_CHECK(ckear_angulo_max() == false);

    set_lws(-75.0f, 1);
    TEST_CHECK(ckear_angulo_max() == true);
}

static void test_ckear_angulo_max_ignores_invalid_or_uncalibrated(void) {
    reset_state();
    set_lws_invalid_angle(1);
    TEST_CHECK(ckear_angulo_max() == false);

    set_lws(90.0f, 0); /* huge angle but not calibrated */
    TEST_CHECK(ckear_angulo_max() == false);
}

static void test_angulo_supera_recentrado(void) {
    reset_state();
    set_lws(66.0f, 1); /* ANGULO_LIMITE_RECENTRADO = 65 */
    TEST_CHECK(angulo_supera_recentrado() == true);

    set_lws(65.0f, 1);
    TEST_CHECK(angulo_supera_recentrado() == false);

    set_lws(64.0f, 1);
    TEST_CHECK(angulo_supera_recentrado() == false);
}

static void test_angulo_motor_centrado(void) {
    reset_state();
    offset = 3.0f;
    int32_t steps = (int32_t)(20.0f * STEPS_PER_DEG);
    Fake_Stepper_SetPosicion(steps);
    TEST_CHECK_NEAR(Angulo_Motor_Centrado(), 20.0f - 3.0f, 0.05f);
}

/* Sequential narrative: motor_lws_diverge keeps debounce state in static
 * locals with no reset hook, so it must be exercised as one continuous
 * timeline rather than independent cases. */
static void test_motor_lws_diverge_sequence(void) {
    reset_state();

    /* Not started yet: never flags, regardless of readings. */
    Fake_Stepper_SetPosicion((int32_t)(50.0f * STEPS_PER_DEG));
    set_lws(0.0f, 1);
    TEST_CHECK(motor_lws_diverge() == false);

    arrancado = true;

    /* Motor and LWS agree: no divergence. */
    Fake_Stepper_SetPosicion(0);
    set_lws(0.0f, 1);
    Fake_HAL_SetTick(0);
    TEST_CHECK(motor_lws_diverge() == false);

    /* Divergence appears (20 deg gap > 8 deg tolerance): starts the timer,
     * but must not trip immediately. */
    Fake_Stepper_SetPosicion((int32_t)(20.0f * STEPS_PER_DEG));
    TEST_CHECK(motor_lws_diverge() == false);

    /* Still within DIVERGENCIA_TIEMPO_MS. */
    Fake_HAL_SetTick(1000);
    TEST_CHECK(motor_lws_diverge() == false);

    /* Past the threshold: sustained divergence trips the fault. */
    Fake_HAL_SetTick(1600);
    TEST_CHECK(motor_lws_diverge() == true);

    /* Resolve the divergence: clears immediately. */
    Fake_Stepper_SetPosicion(0);
    TEST_CHECK(motor_lws_diverge() == false);

    /* Diverge again: timer restarts from scratch, not cumulative. */
    Fake_Stepper_SetPosicion((int32_t)(20.0f * STEPS_PER_DEG));
    Fake_HAL_SetTick(1700);
    TEST_CHECK(motor_lws_diverge() == false); /* just started */
    Fake_HAL_SetTick(1900); /* +200ms, still well under 1500ms window */
    TEST_CHECK(motor_lws_diverge() == false);

    /* An invalid LWS reading resets the debounce instead of tripping. */
    set_lws_invalid_angle(1);
    TEST_CHECK(motor_lws_diverge() == false);

    /* Divergence resumes and needs a fresh full window again. */
    set_lws(0.0f, 1);
    Fake_HAL_SetTick(2000);
    TEST_CHECK(motor_lws_diverge() == false);
    Fake_HAL_SetTick(3600); /* +1600ms from restart */
    TEST_CHECK(motor_lws_diverge() == true);
}

TEST_MAIN_BEGIN()
    TEST_RUN(test_ir_a_grados_clamps_positive);
    TEST_RUN(test_ir_a_grados_clamps_negative);
    TEST_RUN(test_ir_a_grados_within_limit_not_clamped);
    TEST_RUN(test_ir_a_grados_applies_offset);
    TEST_RUN(test_ckear_angulo_max_triggers_above_emergencia);
    TEST_RUN(test_ckear_angulo_max_false_within_limit);
    TEST_RUN(test_ckear_angulo_max_ignores_invalid_or_uncalibrated);
    TEST_RUN(test_angulo_supera_recentrado);
    TEST_RUN(test_angulo_motor_centrado);
    TEST_RUN(test_motor_lws_diverge_sequence);
TEST_MAIN_END()
