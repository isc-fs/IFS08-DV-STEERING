#include "lws_sensor.h"
#include "hal_fakes.h"
#include "test_framework.h"

#define LWS_CAN_ID_STATUS 0x2B0
#define LWS_CAN_ID_CONFIG 0x7C0

static void build_frame(uint8_t *data, int16_t raw_angle, uint8_t raw_speed, uint8_t ok, uint8_t calibrated, uint8_t trimmed) {
    data[0] = (uint8_t)(raw_angle & 0xFF);
    data[1] = (uint8_t)((raw_angle >> 8) & 0xFF);
    data[2] = raw_speed;
    data[3] = (uint8_t)((ok & 0x01) | ((calibrated & 0x01) << 1) | ((trimmed & 0x01) << 2));
}

static void test_wrong_can_id_ignored(void) {
    Fake_HAL_Reset();
    uint8_t data[4];
    build_frame(data, 100, 10, 1, 1, 0);
    TEST_CHECK(LWS_ProcessFrame(0x123, data, 4) == 0);
}

static void test_valid_frame_parses_angle_speed_status(void) {
    Fake_HAL_Reset();
    uint8_t data[4];
    build_frame(data, 123, 10, 1, 1, 0); /* 12.3 deg, 40 deg/s */

    TEST_CHECK(LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4) == 1);

    LWS_Data_t lws = LWS_GetData();
    TEST_CHECK_NEAR(lws.angle, 12.3f, 0.01f);
    TEST_CHECK(lws.angle_valid == 1);
    TEST_CHECK_NEAR(lws.speed, 40.0f, 0.01f);
    TEST_CHECK(lws.speed_valid == 1);
    TEST_CHECK(lws.ok == 1);
    TEST_CHECK(lws.calibrated == 1);
    TEST_CHECK(lws.trimmed == 0);
}

static void test_negative_angle(void) {
    Fake_HAL_Reset();
    uint8_t data[4];
    build_frame(data, -150, 0, 1, 1, 0); /* -15.0 deg */

    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
    LWS_Data_t lws = LWS_GetData();
    TEST_CHECK_NEAR(lws.angle, -15.0f, 0.01f);
    TEST_CHECK(lws.angle_valid == 1);
}

static void test_angle_sentinel_invalid(void) {
    Fake_HAL_Reset();
    uint8_t data[4];
    build_frame(data, (int16_t)0x7FFF, 10, 1, 1, 0);

    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
    LWS_Data_t lws = LWS_GetData();
    TEST_CHECK(lws.angle_valid == 0);
    TEST_CHECK_NEAR(lws.angle, 0.0f, 0.001f);
}

static void test_speed_unsigned_high_range(void) {
    /* Datasheet: velocidad SIN signo, 0..1016 grados/s a 4 grados/s/bit.
     * 200 * 4 = 800 grados/s: un cast a int8 la volveria negativa. */
    Fake_HAL_Reset();
    uint8_t data[4];
    build_frame(data, 50, 200, 1, 1, 0);

    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
    LWS_Data_t lws = LWS_GetData();
    TEST_CHECK(lws.speed_valid == 1);
    TEST_CHECK_NEAR(lws.speed, 800.0f, 0.01f);
}

static void test_speed_sentinel_invalid(void) {
    Fake_HAL_Reset();
    uint8_t data[4];
    build_frame(data, 50, 0xFF, 1, 1, 0);

    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
    LWS_Data_t lws = LWS_GetData();
    TEST_CHECK(lws.speed_valid == 0);
    TEST_CHECK_NEAR(lws.speed, 0.0f, 0.001f);
}

static void test_staleness_and_health_gate(void) {
    // Nota: los estaticos del modulo (lws_visto/lws_last_rx) persisten entre
    // tests (no hay hook de reset), asi que no se puede afirmar el estado
    // "sin ningun frame todavia" a mitad de la narrativa; se verifican el
    // timeout y el gate de calibracion, que si son deterministas aqui.
    Fake_HAL_Reset();
    uint8_t data[4];
    build_frame(data, 100, 10, 1, 1, 0);   // valido + calibrado
    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
    TEST_CHECK(LWS_Fresca() == true);
    TEST_CHECK(LWS_Sano() == true);

    // Pasado el timeout sin nuevos frames: se vuelve no vigente -> no sano
    Fake_HAL_AdvanceTick(LWS_TIMEOUT_MS + 1);
    TEST_CHECK(LWS_Fresca() == false);
    TEST_CHECK(LWS_Sano() == false);

    // Un frame valido pero sin calibrar tampoco es sano
    Fake_HAL_Reset();
    build_frame(data, 100, 10, 1, 0, 0);   // calibrated=0
    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
    TEST_CHECK(LWS_Fresca() == true);
    TEST_CHECK(LWS_Sano() == false);

    // OK=0 (failure mode del datasheet) tampoco es sano, aunque el frame
    // trajera un angulo no-sentinel
    Fake_HAL_Reset();
    build_frame(data, 100, 10, 0, 1, 0);   // ok=0
    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
    TEST_CHECK(LWS_Fresca() == true);
    TEST_CHECK(LWS_Sano() == false);
}

static void test_predicados_confirmacion_cal(void) {
    LWS_Data_t d = {0};

    d.calibrated = 0;
    TEST_CHECK(LWS_Cal_ResetConfirmado(&d) == true);
    d.calibrated = 1;
    TEST_CHECK(LWS_Cal_ResetConfirmado(&d) == false);

    // cero confirmado: CAL=1, angulo valido y ~0
    d.calibrated = 1; d.angle_valid = 1; d.angle = 0.3f;
    TEST_CHECK(LWS_Cal_CeroConfirmado(&d) == true);
    d.angle = -0.9f;
    TEST_CHECK(LWS_Cal_CeroConfirmado(&d) == true);
    d.angle = 5.0f;                       // volante no estaba recto
    TEST_CHECK(LWS_Cal_CeroConfirmado(&d) == false);
    d.angle = 0.0f; d.angle_valid = 0;    // sentinel 0x7FFF
    TEST_CHECK(LWS_Cal_CeroConfirmado(&d) == false);
    d.angle_valid = 1; d.calibrated = 0;  // CAL no volvio a 1
    TEST_CHECK(LWS_Cal_CeroConfirmado(&d) == false);
}

static void test_short_lws_frame_rejected(void) {
    Fake_HAL_Reset();
    uint8_t good[4];
    build_frame(good, 100, 10, 1, 1, 0);   // 10.0 deg valido
    LWS_ProcessFrame(LWS_CAN_ID_STATUS, good, 4);

    uint8_t corto[4];
    build_frame(corto, 500, 10, 1, 1, 0);  // 50.0 deg, pero llega truncado
    TEST_CHECK(LWS_ProcessFrame(LWS_CAN_ID_STATUS, corto, 3) == 0);  // DLC<4 -> ignorar
    // El angulo no debe haberse actualizado a partir del frame corto
    LWS_Data_t lws = LWS_GetData();
    TEST_CHECK_NEAR(lws.angle, 10.0f, 0.01f);
}

static void test_calibrate_sin_confirmacion_falla(void) {
    /* En host no hay ISR de RX que entregue frames durante la llamada, asi
     * que el sensor "no confirma": LWS_Calibrate debe devolver HAL_ERROR
     * pero haber enviado la secuencia completa del datasheet
     * (CCW=5h borrar y despues CCW=3h fijar cero). */
    Fake_HAL_Reset();
    Fake_HAL_SetAutoAdvance(100);   // que las esperas activas terminen
    TEST_CHECK(LWS_Calibrate(NULL) == HAL_ERROR);
    Fake_HAL_SetAutoAdvance(0);
    TEST_CHECK(fake_can_tx_count == 2);
    /* Last frame sent is the "set zero" command (CCW=0x03) */
    TEST_CHECK(fake_can_tx_last.identifier == LWS_CAN_ID_CONFIG);
    TEST_CHECK((fake_can_tx_last.data[0] & 0x07) == 0x03);
}

TEST_MAIN_BEGIN()
    TEST_RUN(test_wrong_can_id_ignored);
    TEST_RUN(test_valid_frame_parses_angle_speed_status);
    TEST_RUN(test_negative_angle);
    TEST_RUN(test_angle_sentinel_invalid);
    TEST_RUN(test_speed_unsigned_high_range);
    TEST_RUN(test_speed_sentinel_invalid);
    TEST_RUN(test_staleness_and_health_gate);
    TEST_RUN(test_predicados_confirmacion_cal);
    TEST_RUN(test_short_lws_frame_rejected);
    TEST_RUN(test_calibrate_sin_confirmacion_falla);
TEST_MAIN_END()
