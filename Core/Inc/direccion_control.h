#ifndef DIRECCION_CONTROL_H
#define DIRECCION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* Parametros de control (ajustar segun el hardware fisico) */
#define REDUCTORA 20                                        //Relacion de la reductora + engranajes
#define ANGULO_LIMITE_MOTOR 60                               //Angulo que el motor no excedera (por defecto, sin calibracion)
#define ANGULO_LIMITE_RECENTRADO (ANGULO_LIMITE_MOTOR + 5)   //Si se supera, se intenta volver a 0 antes de apagar
#define ANGULO_LIMITE_EMERGENCIA 70                          //Angulo en el que se apaga el motor por emergencia
#define STEPS_POR_REVOLUCION 1600
#define HOMING_SETTLE_MS 1000                                //Margen tras habilitar el driver antes de mover (asentamiento)
#define HOMING_TIMEOUT_MS 4000                               //Tiempo maximo para alcanzar el centro en el homing
#define RECENTRADO_TIMEOUT_MS 4000                           //Tiempo maximo para volver a 0 antes de apagar
#define DIVERGENCIA_ANGULO_MAX 8.0f                          //Tolerancia motor vs LWS antes de sospechar perdida de pasos (ajustar en banco)
#define DIVERGENCIA_TIEMPO_MS 1500                            //Margen antes de declarar fallo: cubre la rampa de aceleracion/frenado

/* Alimentacion del driver del motor --------------------------------------
 * La placa PCB_DV_DIR no lleva ninguna linea ENABLE hasta el driver: lo unico
 * que da o quita potencia al motor es el rele K1 (TE RTE24012, 2 form C, bobina
 * 12V/360R), cuya bobina conmuta PB6 (RELE_DRIVER) a traves del MOSFET Q1. PB6
 * alto -> bobina energizada. El viejo D6 (PB9) NO esta conectado a esta placa.
 *
 * POLARIDAD (medida en banco, no deducida): con la placa sin alimentar hay
 * continuidad J2+ <-> J3+, o sea que Relay_Out esta en los contactos NC
 * (12/22; los NO, 14/24, quedan al aire). Energizar la bobina CORTA la
 * potencia, asi que el nivel de PB6 va INVERTIDO respecto al viejo D6: de ahi
 * el 1 de abajo. Si algun dia se recablea Relay_Out a los NO, poner a 0.
 * Repetir la medida de continuidad tras cualquier cambio de la placa: un valor
 * equivocado deja el motor ALIMENTADO cuando el firmware cree que lo ha
 * cortado, incluido el camino de corte absoluto.
 *
 * CONSECUENCIA (confirmada por esa medida, no es hipotetica): en reposo el
 * motor esta ALIMENTADO. El corte solo existe mientras el firmware este vivo
 * sujetando PB6 en alto. Cualquier reset, cuelgue o perdida del 3V3 devuelve
 * el rele a reposo y REALIMENTA el motor. Por eso
 * Apagar_Y_Parpadear_Para_Siempre() refresca el IWDG a proposito: si dejara
 * morir el watchdog, el reset resucitaria la potencia que acaba de cortar. */
#define RELE_CORTA_AL_ENERGIZAR 1

// Da (on=true) o corta (on=false) la potencia del driver via el rele K1.
// Unico punto que traduce la intencion a un nivel de pin: ningun otro sitio
// debe escribir RELE_DRIVER_Pin directamente.
void Driver_Power(bool on);

extern float offset;    // Offset de calibracion: "0 grados" logico = posicion fisica centrada
extern bool  arrancado; // true tras completar Arranque(); gatea el chequeo de divergencia

// Limites de runtime. Arrancan en los #define de arriba; la calibracion de
// fin de carrera (calibracion.c) los deriva del semirrango util medido.
// Invariante: angulo_limite_motor < angulo_limite_recentrado < angulo_limite_emergencia.
extern float angulo_limite_motor;
extern float angulo_limite_recentrado;
extern float angulo_limite_emergencia;
void Limites_PorDefecto(void);   // restaura los #define (arranque y tests)

// Activa (por defecto) los gates de LWS_Sano() en la maquina de estados de
// main.c (arranque/settle/homing/operativo). Ponerla a false SOLO para banco
// sin el sensor conectado -- deshabilita esa parte de la supervision de
// seguridad (el motor puede homar y operar sin datos validos del LWS).
// RESTAURAR A true antes de operar con el LWS real.
extern bool LWS_Seguridad_Activa;

void  Ir_a_Grados(float grados);
bool  ckear_angulo_max(void);
bool  angulo_supera_recentrado(void);
float Angulo_Motor_Centrado(void);
bool  motor_lws_diverge(void);

#endif
