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
    CAN_Process_IncomingFrame(CAN_ID_MOTOR_CTRL, on, 1);
    TEST_CHECK(G_SistemaCAN.motor_start == 1);

    uint8_t off[8] = {0};
    CAN_Process_IncomingFrame(CAN_ID_MOTOR_CTRL, off, 1);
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

    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, data, 4);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, 123.45f, 0.01f);
}

static void test_process_incoming_frame_unknown_id_noop(void) {
    reset();
    G_SistemaCAN.motor_start = 1;
    G_SistemaCAN.angulo_deseado = 42.0f;

    uint8_t data[8] = {9, 9, 9, 9, 9, 9, 9, 9};
    CAN_Process_IncomingFrame(0x999, data, 8);

    TEST_CHECK(G_SistemaCAN.motor_start == 1);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, 42.0f, 0.001f);
}

static void test_zero_dlc_rejected(void) {
    // DLC=0 no es un comando valido para ninguno de los dos IDs.
    reset();
    G_SistemaCAN.angulo_deseado = 7.0f;
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0x7F};
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, data, 0);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, 7.0f, 0.001f);

    G_SistemaCAN.motor_start = 0;
    uint8_t m[1] = {1};
    CAN_Process_IncomingFrame(CAN_ID_MOTOR_CTRL, m, 0);
    TEST_CHECK(G_SistemaCAN.motor_start == 0);
}

static void test_angulo_short_frame_zero_pads(void) {
    // 0x20 acepta DLC 1-3: los bytes que faltan hasta el int32 se tratan
    // como 0, no se leen del buffer (que podria arrastrar un frame previo).
    reset();
    uint8_t d1[8] = {10, 0xAA, 0xBB, 0xCC};   // solo byte 0 es del frame actual
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, d1, 1);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, 0.10f, 0.001f);   // raw=10

    reset();
    uint8_t d2[8] = {0xFF, 0xFF, 0xAA, 0xBB};   // bytes 2-3 no forman parte del frame (DLC=2)
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, d2, 2);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, 655.35f, 0.01f); // raw=0x0000FFFF=65535

    reset();
    uint8_t d3[8] = {0x00, 0x00, 0x01, 0xCC};
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, d3, 3);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, 655.36f, 0.01f); // raw=0x00010000=65536
}

static void test_dynamics_packing_saturates(void) {
    // Angulos fuera de +-63.5 deg deben saturar a int8, no envolverse de signo.
    reset();
    CAN_Send_DrivingDynamics1(NULL, 70.0f, -90.0f, 0.0f, ESTADO_MOTOR_ON);
    TEST_CHECK((int8_t)fake_can_tx_last.data[2] == 127);    // 70 deg -> +127 (no -116)
    TEST_CHECK((int8_t)fake_can_tx_last.data[3] == -128);   // -90 deg -> -128 (no +76)
}

static void test_command_staleness(void) {
    reset();
    // Sin ningun comando visto: no expira (lo cubre el arranque)
    TEST_CHECK(CAN_ComandoExpirado() == false);
    uint8_t m[1] = {1};
    CAN_Process_IncomingFrame(CAN_ID_MOTOR_CTRL, m, 1);
    TEST_CHECK(CAN_ComandoExpirado() == false);
    Fake_HAL_AdvanceTick(CMD_TIMEOUT_MS + 1);
    TEST_CHECK(CAN_ComandoExpirado() == true);
    // Un comando fresco vuelve a poner el reloj a cero
    CAN_MarcarComandoFresco();
    TEST_CHECK(CAN_ComandoExpirado() == false);
}

static void test_desired_angle_roundtrip(void) {
    float samples[] = {-60.0f, 0.0f, 45.5f, -12.25f, 59.99f};
    for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); i++) {
        reset();
        CAN_Send_DesiredAngle(NULL, samples[i]);
        CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, fake_can_tx_last.data, 4);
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
    TEST_RUN(test_zero_dlc_rejected);
    TEST_RUN(test_angulo_short_frame_zero_pads);
    TEST_RUN(test_dynamics_packing_saturates);
    TEST_RUN(test_command_staleness);
    TEST_RUN(test_desired_angle_roundtrip);
TEST_MAIN_END()
