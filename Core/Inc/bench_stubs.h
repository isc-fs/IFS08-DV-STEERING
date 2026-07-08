#ifndef BENCH_STUBS_H
#define BENCH_STUBS_H

/* Stubs SOLO PARA BANCO / coche elevado. Misma convencion que bench_stubs.h
 * de IFS08-DV-uDV: cada flag a 1 desactiva una parte de la supervision de
 * seguridad para poder probar sin que salte.
 *
 * ============================================================
 *  RESTAURAR TODO A 0 ANTES DE OPERAR EL COCHE EN PISTA
 * ============================================================
 */

/* A 1: los fallos que normalmente disparan el corte absoluto
 * (Apagar_Y_Parpadear_Para_Siempre: halt permanente + difusion de
 * ESTADO_MOTOR_EMERGENCIA en 0x500, que fuerza AS EMERGENCY en la uDV)
 * se SUPRIMEN: se registra un aviso por USB CDC (1 Hz) y el control sigue.
 * Cubre: angulo de emergencia, timeout de comando uDV, divergencia
 * motor/LWS, timeout de homing, limite de recentrado y aborto de arranque.
 * El gate de LWS_Sano() tiene su propio interruptor (LWS_Seguridad_Activa,
 * direccion_control.c). */
#define BENCH_STUB_EMERGENCIA 1

#endif
