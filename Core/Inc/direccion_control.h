#ifndef DIRECCION_CONTROL_H
#define DIRECCION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* Parametros de control (ajustar segun el hardware fisico) */
#define REDUCTORA 20                                        //Relacion de la reductora + engranajes
#define ANGULO_LIMITE_MOTOR 60                               //Angulo que el motor no excedera
#define ANGULO_LIMITE_RECENTRADO (ANGULO_LIMITE_MOTOR + 5)   //Si se supera, se intenta volver a 0 antes de apagar
#define ANGULO_LIMITE_EMERGENCIA 70                          //Angulo en el que se apaga el motor por emergencia
#define STEPS_POR_REVOLUCION 1600
#define HOMING_SETTLE_MS 1000                                //Margen tras habilitar el driver antes de mover (asentamiento)
#define HOMING_TIMEOUT_MS 4000                               //Tiempo maximo para alcanzar el centro en el homing
#define RECENTRADO_TIMEOUT_MS 4000                           //Tiempo maximo para volver a 0 antes de apagar
#define DIVERGENCIA_ANGULO_MAX 8.0f                          //Tolerancia motor vs LWS antes de sospechar perdida de pasos (ajustar en banco)
#define DIVERGENCIA_TIEMPO_MS 1500                            //Margen antes de declarar fallo: cubre la rampa de aceleracion/frenado

extern float offset;    // Offset de calibracion: "0 grados" logico = posicion fisica centrada
extern bool  arrancado; // true tras completar Arranque(); gatea el chequeo de divergencia

void  Ir_a_Grados(float grados);
bool  ckear_angulo_max(void);
bool  angulo_supera_recentrado(void);
float Angulo_Motor_Centrado(void);
bool  motor_lws_diverge(void);

#endif
