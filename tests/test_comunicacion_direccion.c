#include "comunicacion_direccion.h"
#include "hal_fakes.h"
#include "test_framework.h"
#include <stddef.h>
#include <stdint.h>

static void reset(void) {
    Fake_HAL_Reset();
    G_SistemaCAN.motor_start = 0;
    G_SistemaCAN.angulo_deseado = 0.0f;
}

static void test_motor_start_sends_correct_byte(void) {
    reset();
    TEST_CHECK(CAN_Send_MotorStart(NULL, 1) == HAL_OK);
    TEST_CHECK(fake_can_tx_last.identifier == CAN_ID_MOTOR_CTRL);
    TEST_CHECK(fake_can_tx_last.data_length == 1);
    TEST_CHECK(fake_can_tx_last.data[0] == 1);

    reset();
    CAN_Send_MotorStart(NULL, 0);
    TEST_CHECK(fake_can_tx_last.data[0] == 0);
}

static void test_desired_angle_scaling_positive(void) {
    reset();
    CAN_Send_DesiredAngle(NULL, 45.5f);
    TEST_CHECK(fake_can_tx_last.identifier == CAN_ID_ANGULO_CMD);
    TEST_CHECK(fake_can_tx_last.data_length == 4);

    int32_t raw = (int32_t)(fake_can_tx_last.data[0] | (fake_can_tx_last.data[1] << 8) |
                             (fake_can_tx_last.data[2] << 16) | (fake_can_tx_last.data[3] << 24));
    TEST_CHECK(raw == 4550);
}

static void test_desired_angle_scaling_negative(void) {
    reset();
    CAN_Send_DesiredAngle(NULL, -30.25f);

    int32_t raw = (int32_t)(fake_can_tx_last.data[0] | (fake_can_tx_last.data[1] << 8) |
                             (fake_can_tx_last.data[2] << 16) | (fake_can_tx_last.data[3] << 24));
    TEST_CHECK(raw == -3025);
}

static void test_driving_dynamics_packing(void) {
    reset();
    CAN_Send_DrivingDynamics1(NULL, 12.5f, -8.0f, 3.5f, ESTADO_MOTOR_ON);

    TEST_CHECK(fake_can_tx_last.identifier == CAN_ID_DV_DRIVING_DYNAMICS_1);
    TEST_CHECK(fake_can_tx_last.data_length == 8);
    TEST_CHECK(fake_can_tx_last.data[0] == 0);
    TEST_CHECK(fake_can_tx_last.data[1] == 0);
    TEST_CHECK((int8_t)fake_can_tx_last.data[2] == 25);   /* 12.5 * 2  */
    TEST_CHECK((int8_t)fake_can_tx_last.data[3] == -16);  /* -8.0 * 2  */
    TEST_CHECK((int8_t)fake_can_tx_last.data[4] == 7);    /* 3.5 * 2   */
    TEST_CHECK((int8_t)fake_can_tx_last.data[5] == ESTADO_MOTOR_ON);
}

static void test_driving_dynamics_emergencia_state(void) {
    reset();
    CAN_Send_DrivingDynamics1(NULL, 0.0f, 0.0f, 0.0f, ESTADO_MOTOR_EMERGENCIA);
    TEST_CHECK((int8_t)fake_can_tx_last.data[5] == ESTADO_MOTOR_EMERGENCIA);

    reset();
    CAN_Send_DrivingDynamics1(NULL, 0.0f, 0.0f, 0.0f, ESTADO_MOTOR_OFF);
    TEST_CHECK((int8_t)fake_can_tx_last.data[5] == ESTADO_MOTOR_OFF);
}

static void test_process_incoming_frame_motor_start(void) {
    reset();
    uint8_t on[8] = {1};
    CAN_Process_IncomingFrame(CAN_ID_MOTOR_CTRL, on);
    TEST_CHECK(G_SistemaCAN.motor_start == 1);

    uint8_t off[8] = {0};
    CAN_Process_IncomingFrame(CAN_ID_MOTOR_CTRL, off);
    TEST_CHECK(G_SistemaCAN.motor_start == 0);
}

static void test_process_incoming_frame_angulo(void) {
    reset();
    /* 12345 -> 123.45 deg, little endian int32 */
    uint8_t data[8] = {0};
    int32_t raw = 12345;
    data[0] = (uint8_t)(raw & 0xFF);
    data[1] = (uint8_t)((raw >> 8) & 0xFF);
    data[2] = (uint8_t)((raw >> 16) & 0xFF);
    data[3] = (uint8_t)((raw >> 24) & 0xFF);

    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, data);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, 123.45f, 0.01f);
}

static void test_process_incoming_frame_unknown_id_noop(void) {
    reset();
    G_SistemaCAN.motor_start = 1;
    G_SistemaCAN.angulo_deseado = 42.0f;

    uint8_t data[8] = {9, 9, 9, 9, 9, 9, 9, 9};
    CAN_Process_IncomingFrame(0x999, data);

    TEST_CHECK(G_SistemaCAN.motor_start == 1);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, 42.0f, 0.001f);
}

static void test_desired_angle_roundtrip(void) {
    float samples[] = {-60.0f, 0.0f, 45.5f, -12.25f, 59.99f};
    for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); i++) {
        reset();
        CAN_Send_DesiredAngle(NULL, samples[i]);
        CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, fake_can_tx_last.data);
        TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, samples[i], 0.01f);
    }
}

TEST_MAIN_BEGIN()
    TEST_RUN(test_motor_start_sends_correct_byte);
    TEST_RUN(test_desired_angle_scaling_positive);
    TEST_RUN(test_desired_angle_scaling_negative);
    TEST_RUN(test_driving_dynamics_packing);
    TEST_RUN(test_driving_dynamics_emergencia_state);
    TEST_RUN(test_process_incoming_frame_motor_start);
    TEST_RUN(test_process_incoming_frame_angulo);
    TEST_RUN(test_process_incoming_frame_unknown_id_noop);
    TEST_RUN(test_desired_angle_roundtrip);
TEST_MAIN_END()
