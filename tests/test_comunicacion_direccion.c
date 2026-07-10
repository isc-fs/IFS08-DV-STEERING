#include "comunicacion_direccion.h"
#include "hal_fakes.h"
#include "test_framework.h"
#include <stddef.h>
#include <stdint.h>

static void reset(void) {
    Fake_HAL_Reset();
    G_SistemaCAN.motor_start = 0;
    G_SistemaCAN.angulo_deseado = 0.0f;
    G_SistemaCAN.cal_cmd = 0;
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
    CAN_Set_CalArranqueOk(0);   /* byte 6 refleja el flag; por defecto 0 */
    /* Los tres angulos entran en HARDWARE; el packer los cruza a LOGICO
     * (Hardware_a_Logico). Con SENTIDO_DIRECCION=-1 el signo se invierte. */
    CAN_Send_DrivingDynamics1(NULL, 12.5f, -8.0f, 3.5f, ESTADO_MOTOR_ON);

    TEST_CHECK(fake_can_tx_last.identifier == CAN_ID_DV_DRIVING_DYNAMICS_1);
    TEST_CHECK(fake_can_tx_last.data_length == 8);
    TEST_CHECK(fake_can_tx_last.data[0] == 0);
    TEST_CHECK(fake_can_tx_last.data[1] == 0);
    TEST_CHECK((int8_t)fake_can_tx_last.data[2] == -25);  /* -(12.5) * 2 */
    TEST_CHECK((int8_t)fake_can_tx_last.data[3] == 16);   /* -(-8.0) * 2 */
    TEST_CHECK((int8_t)fake_can_tx_last.data[4] == -7);   /* -(3.5) * 2  */
    TEST_CHECK((int8_t)fake_can_tx_last.data[5] == ESTADO_MOTOR_ON);
    TEST_CHECK(fake_can_tx_last.data[6] == 0);            /* cal arranque no OK */
}

static void test_driving_dynamics_cal_arranque_flag(void) {
    /* El flag de calibracion de arranque (byte 6) se difunde de forma
     * continua: una vez fijado, todos los 0x528 posteriores lo llevan. */
    reset();
    CAN_Set_CalArranqueOk(1);
    CAN_Send_DrivingDynamics1(NULL, 0.0f, 0.0f, 0.0f, ESTADO_MOTOR_OFF);
    TEST_CHECK(fake_can_tx_last.data[6] == 1);

    CAN_Set_CalArranqueOk(0);
    CAN_Send_DrivingDynamics1(NULL, 0.0f, 0.0f, 0.0f, ESTADO_MOTOR_OFF);
    TEST_CHECK(fake_can_tx_last.data[6] == 0);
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

    /* Entrada 0x521 LOGICO -> angulo_deseado en HARDWARE: con SENTIDO=-1 un
     * +123.45 logico aterriza como -123.45 hardware. */
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, data, 4);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, -123.45f, 0.01f);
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
    // 0x521 acepta DLC 1-3: los bytes que faltan hasta el int32 se tratan
    // como 0, no se leen del buffer (que podria arrastrar un frame previo).
    reset();
    uint8_t d1[8] = {10, 0xAA, 0xBB, 0xCC};   // solo byte 0 es del frame actual
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, d1, 1);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, -0.10f, 0.001f);  // raw=10, invertido (SENTIDO=-1)

    reset();
    uint8_t d2[8] = {0xFF, 0xFF, 0xAA, 0xBB};   // bytes 2-3 no forman parte del frame (DLC=2)
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, d2, 2);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, -655.35f, 0.01f); // raw=0x0000FFFF=65535, invertido

    reset();
    uint8_t d3[8] = {0x00, 0x00, 0x01, 0xCC};
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, d3, 3);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, -655.36f, 0.01f); // raw=0x00010000=65536, invertido
}

static void test_dynamics_packing_saturates(void) {
    // Angulos fuera de +-63.5 deg deben saturar a int8, no envolverse de signo.
    reset();
    // Con SENTIDO=-1 el packer invierte antes de saturar: 70 H -> -70 logico
    // -> satura a -128 (no envuelve a +116); -90 H -> +90 -> satura a +127.
    CAN_Send_DrivingDynamics1(NULL, 70.0f, -90.0f, 0.0f, ESTADO_MOTOR_ON);
    TEST_CHECK((int8_t)fake_can_tx_last.data[2] == -128);   // -(70) deg -> -128
    TEST_CHECK((int8_t)fake_can_tx_last.data[3] == 127);    // -(-90) deg -> +127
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
    // CAN_Send_DesiredAngle es un emisor en dominio LOGICO (lo que mandaria una
    // uDV); la recepcion 0x521 cruza a HARDWARE (Logico_a_Hardware). Por eso el
    // "ida y vuelta" ya no es identidad: el valor recibido queda invertido por
    // SENTIDO_DIRECCION. Ejercita el flip de entrada de extremo a extremo.
    float samples[] = {-60.0f, 0.0f, 45.5f, -12.25f, 59.99f};
    for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); i++) {
        reset();
        CAN_Send_DesiredAngle(NULL, samples[i]);
        CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, fake_can_tx_last.data, 4);
        TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, SENTIDO_DIRECCION * samples[i], 0.01f);
    }
}

static void test_sentido_direccion_flip(void) {
    // Contrato de la inversion mecanica (SENTIDO_DIRECCION): la uDV/pipeline
    // hablan LOGICO (positivo = derecha) y la direccion invierte en la frontera
    // CAN. La entrada L->H y la telemetria H->L usan el mismo factor, de modo
    // que lo que el operador manda es lo que la uDV vuelve a leer.

    // --- Entrada 0x521 (L -> H): +50.00 deg logicos -> SENTIDO*50 hardware ---
    reset();
    int32_t raw = 5000;   // +50.00 deg (x100)
    uint8_t data[8] = { (uint8_t)(raw & 0xFF), (uint8_t)((raw >> 8) & 0xFF),
                        (uint8_t)((raw >> 16) & 0xFF), (uint8_t)((raw >> 24) & 0xFF) };
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, data, 4);
    TEST_CHECK_NEAR(G_SistemaCAN.angulo_deseado, SENTIDO_DIRECCION * 50.0f, 0.01f);

    // --- Telemetria 0x528 (H -> L): angulo hardware +40 -> SENTIDO*40 logico
    //     (x0.5 deg/bit -> SENTIDO*80 en el byte) ---
    reset();
    CAN_Send_DrivingDynamics1(NULL, 40.0f, 40.0f, 40.0f, ESTADO_MOTOR_ON);
    int8_t esperado = (int8_t)(SENTIDO_DIRECCION * 80);   /* 40 * 2 */
    TEST_CHECK((int8_t)fake_can_tx_last.data[2] == esperado);
    TEST_CHECK((int8_t)fake_can_tx_last.data[3] == esperado);
    TEST_CHECK((int8_t)fake_can_tx_last.data[4] == esperado);

    // --- Invariante para el operador: manda +30 (L), la direccion lo guarda en
    //     H, y al reempaquetar el target en 0x528 vuelve a ver +30 (L). El flip
    //     se cancela: independiente del valor de SENTIDO_DIRECCION. ---
    reset();
    int32_t raw2 = 3000;  // +30.00 deg logicos
    uint8_t d2[8] = { (uint8_t)(raw2 & 0xFF), (uint8_t)((raw2 >> 8) & 0xFF),
                      (uint8_t)((raw2 >> 16) & 0xFF), (uint8_t)((raw2 >> 24) & 0xFF) };
    CAN_Process_IncomingFrame(CAN_ID_ANGULO_CMD, d2, 4);
    CAN_Send_DrivingDynamics1(NULL, 0.0f, G_SistemaCAN.angulo_deseado, 0.0f, ESTADO_MOTOR_ON);
    TEST_CHECK((int8_t)fake_can_tx_last.data[3] == 60);   /* +30 L de nuevo -> 30*2 */
}

static void test_cal_cmd_incoming(void) {
    reset();
    uint8_t c[1] = {1};
    CAN_Process_IncomingFrame(CAN_ID_CAL_CMD, c, 1);
    TEST_CHECK(G_SistemaCAN.cal_cmd == 1);

    // 0x522 NO refresca la vigencia del comando 0x520/0x521: con un 0x520
    // fresco, recibir 0x522 durante la espera no evita la expiracion.
    uint8_t m[1] = {1};
    CAN_Process_IncomingFrame(CAN_ID_MOTOR_CTRL, m, 1);
    Fake_HAL_AdvanceTick(CMD_TIMEOUT_MS / 2);
    CAN_Process_IncomingFrame(CAN_ID_CAL_CMD, c, 1);
    Fake_HAL_AdvanceTick(CMD_TIMEOUT_MS / 2 + 1);
    TEST_CHECK(CAN_ComandoExpirado() == true);

    // frame corto (DLC=0): descartado
    reset();
    CAN_Process_IncomingFrame(CAN_ID_CAL_CMD, c, 0);
    TEST_CHECK(G_SistemaCAN.cal_cmd == 0);
}

static void test_cal_status_packing(void) {
    reset();
    // fase=6 (BARRIDO_POS), error=0, centro=+1.5, semirrango=72.0, limite=62.0
    CAN_Send_CalStatus(NULL, 6, 0, 1.5f, 72.0f, 62.0f);
    TEST_CHECK(fake_can_tx_last.identifier == CAN_ID_CAL_STATUS);
    TEST_CHECK(fake_can_tx_last.data_length == FDCAN_DLC_BYTES_8);
    TEST_CHECK(fake_can_tx_last.data[0] == 6);
    TEST_CHECK(fake_can_tx_last.data[1] == 0);
    int16_t centro = (int16_t)(fake_can_tx_last.data[2] | (fake_can_tx_last.data[3] << 8));
    int16_t semi   = (int16_t)(fake_can_tx_last.data[4] | (fake_can_tx_last.data[5] << 8));
    int16_t lim    = (int16_t)(fake_can_tx_last.data[6] | (fake_can_tx_last.data[7] << 8));
    TEST_CHECK(centro == 15);
    TEST_CHECK(semi == 720);
    TEST_CHECK(lim == 620);

    // angulo negativo y saturacion
    CAN_Send_CalStatus(NULL, 10, 3, -5.0f, 10000.0f, 0.0f);
    centro = (int16_t)(fake_can_tx_last.data[2] | (fake_can_tx_last.data[3] << 8));
    semi   = (int16_t)(fake_can_tx_last.data[4] | (fake_can_tx_last.data[5] << 8));
    TEST_CHECK(centro == -50);
    TEST_CHECK(semi == 32767);
}

TEST_MAIN_BEGIN()
    TEST_RUN(test_motor_start_sends_correct_byte);
    TEST_RUN(test_desired_angle_scaling_positive);
    TEST_RUN(test_desired_angle_scaling_negative);
    TEST_RUN(test_driving_dynamics_packing);
    TEST_RUN(test_driving_dynamics_cal_arranque_flag);
    TEST_RUN(test_driving_dynamics_emergencia_state);
    TEST_RUN(test_process_incoming_frame_motor_start);
    TEST_RUN(test_process_incoming_frame_angulo);
    TEST_RUN(test_process_incoming_frame_unknown_id_noop);
    TEST_RUN(test_zero_dlc_rejected);
    TEST_RUN(test_angulo_short_frame_zero_pads);
    TEST_RUN(test_dynamics_packing_saturates);
    TEST_RUN(test_command_staleness);
    TEST_RUN(test_desired_angle_roundtrip);
    TEST_RUN(test_sentido_direccion_flip);
    TEST_RUN(test_cal_cmd_incoming);
    TEST_RUN(test_cal_status_packing);
TEST_MAIN_END()
