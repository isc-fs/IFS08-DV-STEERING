#include "calibracion.h"
#include "cal_storage.h"
#include "direccion_control.h"
#include "lws_sensor.h"
#include "fake_stepper.h"
#include "hal_fakes.h"
#include "test_framework.h"

/*
 * Como test_direccion_control.c, este archivo corre como UNA narrativa
 * continua: calibracion.c guarda su estado en estaticos de archivo sin
 * hook de reset, asi que los escenarios se encadenan (cada uno parte del
 * estado en que dejo el anterior) y el reloj fake solo avanza, nunca
 * retrocede. No reordenar los TEST_RUN.
 */

#define LWS_CAN_ID_STATUS 0x2B0

static const float STEPS_PER_DEG = (STEPS_POR_REVOLUCION * REDUCTORA) / 360.0f;

/* --- Fake de persistencia en RAM (sustituye a cal_storage_flash.c) ----- */
static Cal_Persist_t fake_registro;
static int fake_hay_registro = 0;
static int fake_guardados = 0;
static int fake_fallar_guardado = 0;

bool CalStorage_Guardar(const Cal_Persist_t *r) {
    if (fake_fallar_guardado) return false;
    fake_registro = *r;
    fake_hay_registro = 1;
    fake_guardados++;
    return true;
}

bool CalStorage_Cargar(Cal_Persist_t *r) {
    if (!fake_hay_registro) return false;
    *r = fake_registro;
    return true;
}

/* --- Reloj y LWS ------------------------------------------------------- */
static uint32_t now_ms = 0;

static void set_lws(float angle_deg, uint8_t calibrated) {
    int16_t raw = (int16_t)(angle_deg * 10.0f);
    uint8_t data[4];
    data[0] = (uint8_t)(raw & 0xFF);
    data[1] = (uint8_t)((raw >> 8) & 0xFF);
    data[2] = 0xFF;
    data[3] = (uint8_t)(0x01 | ((calibrated & 0x01) << 1));
    LWS_ProcessFrame(LWS_CAN_ID_STATUS, data, 4);
}

/* Un ciclo de 20 ms: avanza el reloj, refresca el LWS y tickea la cal. */
static void paso(float lws_angle) {
    now_ms += 20;
    Fake_HAL_SetTick(now_ms);
    set_lws(lws_angle, 1);
    Cal_Tick(now_ms);
}

static void pasos(uint32_t ms, float lws_angle) {
    for (uint32_t t = 0; t < ms; t += 20) paso(lws_angle);
}

/* Ciclo con el stepper "siguiendo" instantaneamente el ultimo objetivo,
 * para que la divergencia motor/LWS no se dispare en el barrido. */
static void paso_motor(float lws_angle) {
    Fake_Stepper_SetPosicion(Fake_Stepper_LastTarget());
    paso(lws_angle);
}

static void pasos_motor(uint32_t ms, float lws_angle) {
    for (uint32_t t = 0; t < ms; t += 20) paso_motor(lws_angle);
}

static GPIO_PinState d6(void) { return Fake_GPIO_ReadLast(GPIOB, D6_Pin); }

/* --- Escenarios --------------------------------------------------------- */

static void test_checksum_y_registro_valido(void) {
    Cal_Persist_t r = { CAL_MAGIC, 75.0f, -72.0f, 0u, {0} };
    r.crc = Cal_Checksum(&r);
    TEST_CHECK(Cal_RegistroValido(&r));

    Cal_Persist_t mal = r;
    mal.crc ^= 1u;
    TEST_CHECK(!Cal_RegistroValido(&mal));

    mal = r;
    mal.magic = 0xFFFFFFFFu;
    TEST_CHECK(!Cal_RegistroValido(&mal));

    /* un registro todo-ceros o todo-0xFF (flash borrada) nunca valida */
    Cal_Persist_t ceros = {0};
    TEST_CHECK(!Cal_RegistroValido(&ceros));
}

static void test_init_sin_registro_deja_defaults(void) {
    fake_hay_registro = 0;
    Cal_Init();
    TEST_CHECK(!Cal_Calibrada());
    TEST_CHECK_NEAR(angulo_limite_motor, (float)ANGULO_LIMITE_MOTOR, 0.01f);
    TEST_CHECK_NEAR(angulo_limite_emergencia, (float)ANGULO_LIMITE_EMERGENCIA, 0.01f);
}

static void test_init_con_registro_aplica_limites(void) {
    Cal_Persist_t r = { CAL_MAGIC, 75.0f, -72.0f, 0u, {0} };
    r.crc = Cal_Checksum(&r);
    fake_registro = r;
    fake_hay_registro = 1;
    Cal_Init();
    TEST_CHECK(Cal_Calibrada());
    /* semirrango util = min(75, 72) = 72 */
    TEST_CHECK_NEAR(Cal_SemirrangoUtil(), 72.0f, 0.01f);
    TEST_CHECK_NEAR(Cal_Centro(), 1.5f, 0.01f);
    TEST_CHECK_NEAR(angulo_limite_motor, 72.0f - CAL_MARGEN_MOTOR, 0.01f);
    TEST_CHECK_NEAR(angulo_limite_recentrado, 72.0f - CAL_MARGEN_RECENTRADO, 0.01f);
    TEST_CHECK_NEAR(angulo_limite_emergencia, 72.0f - CAL_MARGEN_EMERGENCIA, 0.01f);
}

static void test_init_con_registro_implausible_deja_defaults(void) {
    Limites_PorDefecto();
    Cal_Persist_t r = { CAL_MAGIC, 20.0f, -18.0f, 0u, {0} };  /* semirrango 18 < CAL_SEMIRRANGO_MIN */
    r.crc = Cal_Checksum(&r);
    fake_registro = r;
    fake_hay_registro = 1;
    Cal_Init();
    TEST_CHECK_NEAR(angulo_limite_motor, (float)ANGULO_LIMITE_MOTOR, 0.01f);
}

static void test_flujo_completo(void) {
    fake_hay_registro = 0;
    fake_guardados = 0;
    Limites_PorDefecto();
    Fake_Stepper_Reset();
    offset = 0.0f;
    arrancado = false;

    Cal_Iniciar(now_ms);
    TEST_CHECK(Cal_Activa());
    TEST_CHECK(Cal_Fase() == CAL_EXTREMO_A);
    TEST_CHECK(d6() == GPIO_PIN_RESET);          /* motor libre */

    /* tope A: +76 deg mantenido */
    pasos(CAL_ESTABLE_MS + 200, 76.0f);
    TEST_CHECK(Cal_Fase() == CAL_EXTREMO_B);

    /* pasar por el centro no captura (|ang| < CAL_ANGULO_MIN_EXTREMO) */
    pasos(500, 5.0f);
    TEST_CHECK(Cal_Fase() == CAL_EXTREMO_B);

    /* tope B: -73 deg mantenido -> valida, persiste y aplica limites */
    pasos(CAL_ESTABLE_MS + 200, -73.0f);
    TEST_CHECK(Cal_Fase() == CAL_VOLVER_CENTRO);
    TEST_CHECK(fake_guardados == 1);
    TEST_CHECK_NEAR(fake_registro.extremo_pos, 76.0f, 0.11f);  /* resolucion LWS 0.1 deg */
    TEST_CHECK_NEAR(fake_registro.extremo_neg, -73.0f, 0.11f);
    TEST_CHECK_NEAR(angulo_limite_motor, 73.0f - CAL_MARGEN_MOTOR, 0.11f);

    /* volante de vuelta cerca del centro -> arranca el barrido */
    pasos(CAL_CENTRO_VOLVER_MS + 200, 2.0f);
    TEST_CHECK(Cal_Fase() == CAL_MOTOR_SETTLE);
    TEST_CHECK(d6() == GPIO_PIN_SET);

    /* asentamiento -> homing: comanda cancelar el angulo del volante */
    pasos(HOMING_SETTLE_MS + 100, 2.0f);
    TEST_CHECK(Cal_Fase() == CAL_HOMING || Cal_Fase() == CAL_BARRIDO_POS);

    /* el fake nunca "se mueve": homing completa y comanda +limite */
    paso_motor(2.0f);
    TEST_CHECK(Cal_Fase() == CAL_BARRIDO_POS);
    TEST_CHECK(arrancado);
    TEST_CHECK_NEAR(offset, -2.0f, 0.11f);

    float lim = angulo_limite_motor;

    /* barrido +lim: LWS coherente con el motor -> sin divergencia */
    pasos_motor(CAL_VERIF_HOLD_MS + 200, lim);
    TEST_CHECK(Cal_Fase() == CAL_BARRIDO_NEG);

    pasos_motor(CAL_VERIF_HOLD_MS + 200, -lim);
    TEST_CHECK(Cal_Fase() == CAL_BARRIDO_CERO);

    pasos_motor(CAL_VERIF_HOLD_MS + 200, 0.0f);
    TEST_CHECK(Cal_Fase() == CAL_OK);
    TEST_CHECK(!Cal_Activa());
    TEST_CHECK(Cal_Error() == CAL_ERR_NINGUNO);
    TEST_CHECK(d6() == GPIO_PIN_RESET);          /* motor apagado al terminar */
    TEST_CHECK(!arrancado);
}

static void test_segundo_extremo_mismo_signo_no_captura(void) {
    Cal_Iniciar(now_ms);
    pasos(CAL_ESTABLE_MS + 200, 76.0f);
    TEST_CHECK(Cal_Fase() == CAL_EXTREMO_B);
    /* mantener otro angulo POSITIVO: no debe capturarse como tope B */
    pasos(CAL_ESTABLE_MS + 1000, 50.0f);
    TEST_CHECK(Cal_Fase() == CAL_EXTREMO_B);
    Cal_Abortar();
    TEST_CHECK(!Cal_Activa());
    TEST_CHECK(Cal_Fase() == CAL_FALLO);
    TEST_CHECK(Cal_Error() == CAL_ERR_ABORTADO);
    TEST_CHECK(d6() == GPIO_PIN_RESET);
}

static void test_rango_implausible_falla_sin_tocar_limites(void) {
    float lim_previo = angulo_limite_motor;
    Cal_Iniciar(now_ms);
    pasos(CAL_ESTABLE_MS + 200, 35.0f);
    pasos(CAL_ESTABLE_MS + 200, -33.0f);   /* semirrango util 33 < 40 */
    TEST_CHECK(Cal_Fase() == CAL_FALLO);
    TEST_CHECK(Cal_Error() == CAL_ERR_RANGO);
    TEST_CHECK_NEAR(angulo_limite_motor, lim_previo, 0.01f);
}

static void test_centro_desviado_falla(void) {
    Cal_Iniciar(now_ms);
    pasos(CAL_ESTABLE_MS + 200, 100.0f);
    pasos(CAL_ESTABLE_MS + 200, -45.0f);   /* centro 27.5 > CAL_CENTRO_MAX */
    TEST_CHECK(Cal_Fase() == CAL_FALLO);
    TEST_CHECK(Cal_Error() == CAL_ERR_CENTRO);
}

static void test_fallo_de_flash_aborta(void) {
    float lim_previo = angulo_limite_motor;
    fake_fallar_guardado = 1;
    Cal_Iniciar(now_ms);
    pasos(CAL_ESTABLE_MS + 200, 75.0f);
    pasos(CAL_ESTABLE_MS + 200, -70.0f);
    TEST_CHECK(Cal_Fase() == CAL_FALLO);
    TEST_CHECK(Cal_Error() == CAL_ERR_FLASH);
    TEST_CHECK_NEAR(angulo_limite_motor, lim_previo, 0.01f);
    fake_fallar_guardado = 0;
}

static void test_divergencia_en_barrido_falla(void) {
    Fake_Stepper_Reset();
    offset = 0.0f;
    arrancado = false;

    Cal_Iniciar(now_ms);
    pasos(CAL_ESTABLE_MS + 200, 75.0f);
    pasos(CAL_ESTABLE_MS + 200, -72.0f);
    pasos(CAL_CENTRO_VOLVER_MS + 200, 1.0f);
    pasos(HOMING_SETTLE_MS + 100, 1.0f);
    paso_motor(1.0f);
    TEST_CHECK(Cal_Fase() == CAL_BARRIDO_POS);

    /* el motor cree estar en +limite pero el LWS se queda en 30 deg:
     * divergencia sostenida > DIVERGENCIA_TIEMPO_MS -> fallo */
    for (uint32_t t = 0; t < DIVERGENCIA_TIEMPO_MS + CAL_VERIF_HOLD_MS; t += 20) {
        Fake_Stepper_SetPosicion(Fake_Stepper_LastTarget());
        paso(30.0f);
        if (!Cal_Activa()) break;
    }
    TEST_CHECK(Cal_Fase() == CAL_FALLO);
    TEST_CHECK(Cal_Error() == CAL_ERR_DIVERGENCIA);
    TEST_CHECK(d6() == GPIO_PIN_RESET);
}

static void test_timeout_global(void) {
    Cal_Iniciar(now_ms);
    pasos(CAL_TIMEOUT_MS + 1000, 0.0f);   /* nadie toca el volante */
    TEST_CHECK(Cal_Fase() == CAL_FALLO);
    TEST_CHECK(Cal_Error() == CAL_ERR_TIMEOUT);
    TEST_CHECK(!Cal_Activa());
}

/* --- Handshake del 0x30 rechazado (issue #21) --------------------------- */

/* Un rechazo con la calibracion inactiva deja fase=CAL_RECHAZADO + motivo,
 * distinguible de "no llego" (que dejaria la fase en un estado previo, nunca
 * CAL_RECHAZADO). El ultimo motivo registrado es el que se ve. */
static void test_rechazo_visible_en_0x510(void) {
    TEST_CHECK(!Cal_Activa());   /* venimos de un terminal, no de una cal viva */

    Cal_RegistrarRechazo(CAL_ERR_RECHAZO_MOTOR);
    TEST_CHECK(!Cal_Activa());
    TEST_CHECK(Cal_Fase() == CAL_RECHAZADO);
    TEST_CHECK(Cal_Error() == CAL_ERR_RECHAZO_MOTOR);

    Cal_RegistrarRechazo(CAL_ERR_RECHAZO_ESTADO);
    TEST_CHECK(Cal_Fase() == CAL_RECHAZADO);
    TEST_CHECK(Cal_Error() == CAL_ERR_RECHAZO_ESTADO);

    Cal_RegistrarRechazo(CAL_ERR_RECHAZO_CMD);   /* 0x30 con byte0 invalido */
    TEST_CHECK(Cal_Fase() == CAL_RECHAZADO);
    TEST_CHECK(Cal_Error() == CAL_ERR_RECHAZO_CMD);
}

/* Un INICIAR duplicado (rechazo OCUPADO) NO debe pisar la fase de una
 * calibracion en curso: la fase viva la explica y pisarla romperia la FSM. */
static void test_rechazo_no_pisa_calibracion_en_curso(void) {
    Cal_Iniciar(now_ms);
    TEST_CHECK(Cal_Activa());
    TEST_CHECK(Cal_Fase() == CAL_EXTREMO_A);

    Cal_RegistrarRechazo(CAL_ERR_RECHAZO_OCUPADO);
    TEST_CHECK(Cal_Activa());                    /* sigue viva */
    TEST_CHECK(Cal_Fase() == CAL_EXTREMO_A);     /* fase intacta */
    TEST_CHECK(Cal_Error() == CAL_ERR_NINGUNO);

    Cal_Abortar();                               /* limpieza */
    TEST_CHECK(!Cal_Activa());
}

/* Un INICIAR valido posterior borra el latch de rechazo (arranca limpio). */
static void test_rechazo_se_limpia_al_iniciar(void) {
    Cal_RegistrarRechazo(CAL_ERR_RECHAZO_ESTADO);
    TEST_CHECK(Cal_Fase() == CAL_RECHAZADO);

    Cal_Iniciar(now_ms);
    TEST_CHECK(Cal_Activa());
    TEST_CHECK(Cal_Fase() == CAL_EXTREMO_A);
    TEST_CHECK(Cal_Error() == CAL_ERR_NINGUNO);

    Cal_Abortar();                               /* limpieza */
}

TEST_MAIN_BEGIN()
    Fake_HAL_Reset();
    Fake_Stepper_Reset();
    (void)STEPS_PER_DEG;
    TEST_RUN(test_checksum_y_registro_valido);
    TEST_RUN(test_init_sin_registro_deja_defaults);
    TEST_RUN(test_init_con_registro_aplica_limites);
    TEST_RUN(test_init_con_registro_implausible_deja_defaults);
    TEST_RUN(test_flujo_completo);
    TEST_RUN(test_segundo_extremo_mismo_signo_no_captura);
    TEST_RUN(test_rango_implausible_falla_sin_tocar_limites);
    TEST_RUN(test_centro_desviado_falla);
    TEST_RUN(test_fallo_de_flash_aborta);
    TEST_RUN(test_divergencia_en_barrido_falla);
    TEST_RUN(test_timeout_global);
    TEST_RUN(test_rechazo_visible_en_0x510);
    TEST_RUN(test_rechazo_no_pisa_calibracion_en_curso);
    TEST_RUN(test_rechazo_se_limpia_al_iniciar);
TEST_MAIN_END()
