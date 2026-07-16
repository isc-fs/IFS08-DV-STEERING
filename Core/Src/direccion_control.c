#include "direccion_control.h"
#include "main.h"
#include "lws_sensor.h"
#include "stepper.h"

float offset = 0.0f;
bool  arrancado = false;
bool  LWS_Seguridad_Activa = false;

float angulo_limite_motor      = ANGULO_LIMITE_MOTOR;
float angulo_limite_recentrado = ANGULO_LIMITE_RECENTRADO;
float angulo_limite_emergencia = ANGULO_LIMITE_EMERGENCIA;

void Driver_Power(bool on) {
#if RELE_CORTA_AL_ENERGIZAR
  GPIO_PinState nivel = on ? GPIO_PIN_RESET : GPIO_PIN_SET;
#else
  GPIO_PinState nivel = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
#endif
  HAL_GPIO_WritePin(RELE_DRIVER_GPIO_Port, RELE_DRIVER_Pin, nivel);
}

void Limites_PorDefecto(void) {
  angulo_limite_motor      = ANGULO_LIMITE_MOTOR;
  angulo_limite_recentrado = ANGULO_LIMITE_RECENTRADO;
  angulo_limite_emergencia = ANGULO_LIMITE_EMERGENCIA;
}

void Ir_a_Grados(float grados) {
  //Satura el angulo pedido al maximo permitido, sin bloquear el sentido contrario
  if (grados > angulo_limite_motor) grados = angulo_limite_motor;
  else if (grados < -angulo_limite_motor) grados = -angulo_limite_motor;
  grados += offset;
  Ir_a_Posicion((int32_t)(grados * ((STEPS_POR_REVOLUCION * REDUCTORA) / 360.f)));
}

bool ckear_angulo_max(void) {
  LWS_Data_t lws = LWS_GetData();
  if (lws.angle_valid == 1 && lws.calibrated == 1) {
    if (lws.angle > angulo_limite_emergencia || lws.angle < -angulo_limite_emergencia) {
      //Apagar motor por emergencia
      Driver_Power(false);
      return true;
    }
  }
  return false;
}

bool angulo_supera_recentrado(void) {
  LWS_Data_t lws = LWS_GetData();
  if (lws.angle_valid == 1 && lws.calibrated == 1) {
    if (lws.angle > angulo_limite_recentrado || lws.angle < -angulo_limite_recentrado) {
      return true;
    }
  }
  return false;
}

// Angulo que el motor cree haber girado, referido al mismo cero que el LWS (resta el offset de calibracion)
float Angulo_Motor_Centrado(void) {
  return (float)Stepper_Posicion() * (360.0f / (STEPS_POR_REVOLUCION * REDUCTORA)) - offset;
}

// Compara lo que el motor cree haber girado contra lo que el LWS mide de forma independiente.
// Una divergencia sostenida indica perdida de pasos (atasco, sobrecarga, etc.), no un simple retraso de rampa.
bool motor_lws_diverge(void) {
  static uint32_t inicio_divergencia = 0;
  static bool divergiendo = false;

  if (!arrancado) { divergiendo = false; return false; }

  LWS_Data_t lws = LWS_GetData();
  if (lws.angle_valid != 1 || lws.calibrated != 1) { divergiendo = false; return false; }

  float divergencia = Angulo_Motor_Centrado() - lws.angle;
  if (divergencia < 0) divergencia = -divergencia;

  if (divergencia <= DIVERGENCIA_ANGULO_MAX) {
    divergiendo = false;
    return false;
  }

  if (!divergiendo) {
    divergiendo = true;
    inicio_divergencia = HAL_GetTick();
    return false;
  }

  return (HAL_GetTick() - inicio_divergencia) > DIVERGENCIA_TIEMPO_MS;
}
