#include "calibracion.h"
#include "cal_storage.h"
#include "direccion_control.h"
#include "lws_sensor.h"
#include "stepper.h"
#include "main.h"
#include <stdio.h>
#include <stddef.h>
#include <math.h>

static bool       activa = false;
static CalFase_t  fase   = CAL_INACTIVA;
static CalError_t error  = CAL_ERR_NINGUNO;
static bool       calibrada = false;

static uint32_t t_inicio = 0;   /* entrada al modo calibracion (timeout global) */
static uint32_t t_fase   = 0;   /* entrada a la fase actual */

static float extremo_a = 0.0f;      /* primer tope capturado (cualquier signo) */
static float centro = 0.0f;
static float semirrango_util = 0.0f;
static float homing_grados = 0.0f;

/* Detector de angulo mantenido: el LWS debe permanecer sano y dentro de
 * +-CAL_ESTABLE_TOL alrededor de la referencia durante hold_ms. Cualquier
 * salto o perdida del sensor re-arma la referencia (no aborta: el operario
 * esta girando el volante a mano). */
static float    est_ref = 0.0f;
static uint32_t est_t0  = 0;
static bool     est_armado = false;

/* Reposo del barrido: tiempo con el stepper parado en el punto objetivo */
static uint32_t quieto_t0 = 0;
static bool     quieto = false;

static void detector_reset(void) { est_armado = false; }

/* true cuando el angulo actual del LWS lleva hold_ms mantenido y cumple
 * el predicado (abs_min <= |ang| <= abs_max, y signo si signo_req != 0). */
static bool angulo_mantenido(uint32_t now, float abs_min, float abs_max,
                             int signo_req, uint32_t hold_ms, float *capturado) {
  if (!LWS_Sano()) { est_armado = false; return false; }
  LWS_Data_t lws = LWS_GetData();
  float a = lws.angle;
  float mag = fabsf(a);
  if (mag < abs_min || mag > abs_max) { est_armado = false; return false; }
  if (signo_req > 0 && a <= 0.0f) { est_armado = false; return false; }
  if (signo_req < 0 && a >= 0.0f) { est_armado = false; return false; }
  if (!est_armado || fabsf(a - est_ref) > CAL_ESTABLE_TOL) {
    est_armado = true;
    est_ref = a;
    est_t0 = now;
    return false;
  }
  if ((now - est_t0) < hold_ms) return false;
  *capturado = a;
  return true;
}

static void motor_off(void) {
  Stepper_Stop();
  HAL_GPIO_WritePin(GPIOB, D6_Pin, GPIO_PIN_RESET);
  arrancado = false;
}

static void cal_fallo(CalError_t e) {
  motor_off();
  error  = e;
  fase   = CAL_FALLO;
  activa = false;
  printf("CAL: FALLO (codigo %d)\n", (int)e);
}

/* Deriva y aplica los limites de runtime a partir de los dos topes.
 * Se usa el semirrango UTIL (el tope mas cercano en valor absoluto): si el
 * centro del LWS esta desplazado, el limite simetrico nunca puede exceder
 * el tope mas proximo. */
static void aplicar_limites(float pos, float neg) {
  centro = (pos + neg) * 0.5f;
  float su = (pos < -neg) ? pos : -neg;
  semirrango_util = su;
  angulo_limite_motor      = su - CAL_MARGEN_MOTOR;
  angulo_limite_recentrado = su - CAL_MARGEN_RECENTRADO;
  angulo_limite_emergencia = su - CAL_MARGEN_EMERGENCIA;
  calibrada = true;
  printf("CAL: topes %+d/%+d deg -> limites %d/%d/%d deg (centro %+d)\n",
         (int)pos, (int)neg, (int)angulo_limite_motor,
         (int)angulo_limite_recentrado, (int)angulo_limite_emergencia, (int)centro);
}

static CalError_t validar(float pos, float neg) {
  float su = (pos < -neg) ? pos : -neg;
  if (su < CAL_SEMIRRANGO_MIN || su > CAL_SEMIRRANGO_MAX) return CAL_ERR_RANGO;
  if (fabsf((pos + neg) * 0.5f) > CAL_CENTRO_MAX) return CAL_ERR_CENTRO;
  return CAL_ERR_NINGUNO;
}

uint32_t Cal_Checksum(const Cal_Persist_t *r) {
  /* Suma simple de las palabras previas al campo crc, invertida para que
   * un registro todo-ceros o todo-0xFF nunca valide. */
  const uint32_t *w = (const uint32_t *)r;
  uint32_t s = 0;
  for (unsigned i = 0; i < offsetof(Cal_Persist_t, crc) / 4u; i++) s += w[i];
  return ~s;
}

bool Cal_RegistroValido(const Cal_Persist_t *r) {
  return r->magic == CAL_MAGIC && r->crc == Cal_Checksum(r);
}

void Cal_Init(void) {
  Cal_Persist_t r;
  if (CalStorage_Cargar(&r) && Cal_RegistroValido(&r)) {
    if (validar(r.extremo_pos, r.extremo_neg) == CAL_ERR_NINGUNO) {
      aplicar_limites(r.extremo_pos, r.extremo_neg);
      return;
    }
  }
  printf("CAL: sin calibracion en flash, limites por defecto\n");
}

void Cal_Iniciar(uint32_t now) {
  motor_off();
  error = CAL_ERR_NINGUNO;
  fase = CAL_EXTREMO_A;
  activa = true;
  t_inicio = now;
  t_fase = now;
  detector_reset();
  printf("CAL: modo calibracion. Motor libre: lleva el volante a un tope y mantenlo %u s\n",
         (unsigned)(CAL_ESTABLE_MS / 1000u));
}

void Cal_Abortar(void) {
  if (activa) cal_fallo(CAL_ERR_ABORTADO);
}

void Cal_RegistrarRechazo(CalError_t motivo) {
  /* Con una calibracion en curso no se toca la fase: la fase viva (1-8) que ya
   * se difunde en 0x510 explica por si sola por que se ignora un INICIAR
   * duplicado, y pisarla con CAL_RECHAZADO corromperia la FSM de Cal_Tick. */
  if (activa) return;
  fase  = CAL_RECHAZADO;
  error = motivo;
  printf("CAL: 0x30 rechazado (motivo %d)\n", (int)motivo);
}

bool Cal_Activa(void) { return activa; }
CalFase_t Cal_Fase(void) { return fase; }
CalError_t Cal_Error(void) { return error; }
float Cal_Centro(void) { return centro; }
float Cal_SemirrangoUtil(void) { return semirrango_util; }
bool Cal_Calibrada(void) { return calibrada; }

/* Un tramo del barrido de verificacion: el motor viaja hacia el objetivo ya
 * comandado y debe quedarse quieto CAL_VERIF_HOLD_MS sin que la divergencia
 * motor/LWS madure (el hold supera DIVERGENCIA_TIEMPO_MS a proposito).
 * Devuelve true al completarse; los fallos pasan por cal_fallo(). */
static bool barrido_tramo(uint32_t now) {
  if (!LWS_Sano()) { cal_fallo(CAL_ERR_LWS); return false; }
  if (ckear_angulo_max()) { cal_fallo(CAL_ERR_EMERGENCIA); return false; }
  if (motor_lws_diverge()) { cal_fallo(CAL_ERR_DIVERGENCIA); return false; }
  if ((now - t_fase) > CAL_VERIF_TIMEOUT_MS) { cal_fallo(CAL_ERR_TIMEOUT); return false; }
  if (Stepper_Moviendose()) { quieto = false; return false; }
  if (!quieto) { quieto = true; quieto_t0 = now; return false; }
  return (now - quieto_t0) >= CAL_VERIF_HOLD_MS;
}

static void barrido_siguiente(uint32_t now, float objetivo_grados, CalFase_t siguiente) {
  Ir_a_Grados(objetivo_grados);
  quieto = false;
  t_fase = now;
  fase = siguiente;
}

void Cal_Tick(uint32_t now) {
  if (!activa) return;

  if ((now - t_inicio) > CAL_TIMEOUT_MS) { cal_fallo(CAL_ERR_TIMEOUT); return; }

  float capturado;
  switch (fase) {
    case CAL_EXTREMO_A:
      if (angulo_mantenido(now, CAL_ANGULO_MIN_EXTREMO, CAL_SEMIRRANGO_MAX,
                           0, CAL_ESTABLE_MS, &capturado)) {
        extremo_a = capturado;
        detector_reset();
        fase = CAL_EXTREMO_B;
        printf("CAL: tope %+d deg capturado. Ahora el tope contrario\n", (int)extremo_a);
      }
      break;

    case CAL_EXTREMO_B:
      if (angulo_mantenido(now, CAL_ANGULO_MIN_EXTREMO, CAL_SEMIRRANGO_MAX,
                           (extremo_a > 0.0f) ? -1 : +1, CAL_ESTABLE_MS, &capturado)) {
        float pos = (extremo_a > 0.0f) ? extremo_a : capturado;
        float neg = (extremo_a > 0.0f) ? capturado : extremo_a;
        CalError_t v = validar(pos, neg);
        if (v != CAL_ERR_NINGUNO) { cal_fallo(v); break; }
        Cal_Persist_t r = { CAL_MAGIC, pos, neg, 0u, {0} };
        r.crc = Cal_Checksum(&r);
        if (!CalStorage_Guardar(&r)) { cal_fallo(CAL_ERR_FLASH); break; }
        aplicar_limites(pos, neg);
        detector_reset();
        fase = CAL_VOLVER_CENTRO;
        printf("CAL: topes guardados. Devuelve el volante cerca del centro\n");
      }
      break;

    case CAL_VOLVER_CENTRO:
      /* Motor aun apagado: el volante puede estar en un tope, mas alla del
       * nuevo limite blando, y el homing no podria alcanzarlo. */
      if (angulo_mantenido(now, 0.0f, CAL_CENTRO_VOLVER,
                           0, CAL_CENTRO_VOLVER_MS, &capturado)) {
        HAL_GPIO_WritePin(GPIOB, D6_Pin, GPIO_PIN_SET);
        Stepper_ResetPos();
        offset = 0.0f;
        t_fase = now;
        fase = CAL_MOTOR_SETTLE;
        printf("CAL: barrido de verificacion (no toca los topes)\n");
      }
      break;

    case CAL_MOTOR_SETTLE:
      if (!LWS_Sano()) { cal_fallo(CAL_ERR_LWS); break; }
      if ((now - t_fase) >= HOMING_SETTLE_MS) {
        homing_grados = -LWS_GetData().angle;
        Ir_a_Grados(homing_grados);
        t_fase = now;
        fase = CAL_HOMING;
      }
      break;

    case CAL_HOMING:
      if (!LWS_Sano()) { cal_fallo(CAL_ERR_LWS); break; }
      if ((now - t_fase) > HOMING_TIMEOUT_MS) { cal_fallo(CAL_ERR_TIMEOUT); break; }
      if (!Stepper_Moviendose()) {
        offset = homing_grados;
        arrancado = true;   /* habilita el detector de divergencia */
        barrido_siguiente(now, angulo_limite_motor, CAL_BARRIDO_POS);
      }
      break;

    case CAL_BARRIDO_POS:
      if (barrido_tramo(now)) barrido_siguiente(now, -angulo_limite_motor, CAL_BARRIDO_NEG);
      break;

    case CAL_BARRIDO_NEG:
      if (barrido_tramo(now)) barrido_siguiente(now, 0.0f, CAL_BARRIDO_CERO);
      break;

    case CAL_BARRIDO_CERO:
      if (barrido_tramo(now)) {
        motor_off();
        fase = CAL_OK;
        activa = false;
        printf("CAL: calibracion completada y verificada\n");
      }
      break;

    default:
      /* CAL_INACTIVA/CAL_OK/CAL_FALLO nunca deberian llegar con activa=true */
      activa = false;
      break;
  }
}
