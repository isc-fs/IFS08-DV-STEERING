/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "usb_device.h"
#include "usbd_cdc_if.h"

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"


#include "cdc_print.h"
#include "can_bus.h"

#include "lws_sensor.h"
#include "stepper.h"
#include <sys/_intsup.h>
#include <stdbool.h>
#include "comunicacion_direccion.h"
#include "direccion_control.h"
#include "calibracion.h"
#include "bench_stubs.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

// Estados de la maquina no bloqueante de la direccion.
typedef enum {
  DIR_INACTIVO = 0,   // motor apagado, esperando motor_start
  DIR_SETTLE,         // driver habilitado, esperando asentamiento antes de mover
  DIR_HOMING,         // moviendo al centro, esperando llegada
  DIR_OPERATIVO,      // homado: siguiendo angulo_deseado con supervision de seguridad
  DIR_RECENTRANDO     // volviendo a 0 tras superar el limite de recentrado, antes de apagar
} EstadoDireccion_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc3;

CORDIC_HandleTypeDef hcordic;

FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef hfdcan2;
FDCAN_HandleTypeDef hfdcan3;

I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim16;

/* USER CODE BEGIN PV */

FDCAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_FDCAN2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM16_Init(void);
static void MX_FDCAN3_Init(void);
static void MX_ADC3_Init(void);
static void MX_I2C2_Init(void);
static void MX_CORDIC_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Espera activa por HAL_GetTick (sin HAL_Delay). Solo para secuencias de
 * arranque previas al bucle de control; NUNCA en el camino de control. */
static void Espera_ms(uint32_t ms){
  uint32_t t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < ms) { /* spin */ }
}

/* IWDG independiente por registro (el modulo HAL IWDG no esta vendorizado en
 * este repo). Reloj LSI ~32 kHz, prescaler /32 -> 1 kHz, reload 2000 -> ~2 s.
 * El bucle de control es no bloqueante, asi que basta con refrescar una vez por
 * iteracion; el margen de 2 s cubre holgadamente la peor iteracion y la
 * tolerancia del LSI. Un cuelgue con el motor energizado fuerza un reset; al
 * arrancar tras el reset motor_start=0 y MX_GPIO_Init corta la potencia
 * (Driver_Power(false)) en cuanto PB6 pasa a ser salida. Ojo: entre el reset y
 * esa llamada el pin queda en alta impedancia, y con el rele cableado a sus
 * contactos NC eso significa motor ALIMENTADO durante ese arranque.
 * TODO: migrar a IWDG1 nativo de CubeMX (.ioc) en un cambio posterior. */
static void IWDG_Start(void){
  // Orden canonico ST (RM0468/HAL_IWDG_Init): arrancar PRIMERO para habilitar la
  // LSI y el contador; solo entonces la LSI puede limpiar los flags PVU/RVU de SR.
  // (Antes se sondeaba SR con la LSI aun apagada -> spin infinito y boot colgado.)
  IWDG1->KR  = 0x0000CCCCu;   // arrancar el contador (habilita la LSI automaticamente)
  IWDG1->KR  = 0x00005555u;   // habilitar acceso de escritura a PR/RLR
  IWDG1->PR  = 3u;            // prescaler /32 -> 1 kHz
  IWDG1->RLR = 2000u;         // ~2 s
  // Esperar (acotado) a que PR/RLR se apliquen; el timeout evita colgar el boot
  // si la LSI no arrancase por un fallo de silicio.
  uint32_t t0 = HAL_GetTick();
  while (IWDG1->SR != 0u) {
    if ((HAL_GetTick() - t0) > 10u) break;
  }
  IWDG1->KR  = 0x0000AAAAu;   // recargar
}
static inline void IWDG_Refresh(void){ IWDG1->KR = 0x0000AAAAu; }

#if BENCH_STUB_EMERGENCIA
/* Modo banco: en lugar del corte absoluto se avisa por CDC (limitado a 1 Hz
 * para no inundar la cola) y el control continua. */
static void Stub_Aviso_Emergencia(const char *motivo){
  static uint32_t t_aviso = 0;
  uint32_t now = HAL_GetTick();
  if(now - t_aviso >= 1000u){
    t_aviso = now;
    printf("STUB: emergencia '%s' SUPRIMIDA (BENCH_STUB_EMERGENCIA=1)\n", motivo);
  }
  // ckear_angulo_max() corta la potencia como efecto lateral antes de devolver
  // true; con la emergencia stubbeada el driver debe seguir alimentado.
  Driver_Power(true);
}
#define FALLO_EMERGENCIA(motivo) Stub_Aviso_Emergencia(motivo)
#else
#define FALLO_EMERGENCIA(motivo) do { printf("%s, apagando motor\n", motivo); Apagar_Y_Parpadear_Para_Siempre(); } while(0)
#endif

// Corte absoluto: para el motor (potencia + generacion de pulsos STEP), avisa a
// uDV por CAN y parpadea el LED de estado para siempre (requiere reset fisico).
// No retorna. Espera activa sin HAL_Delay: temporiza el parpadeo/TX por HAL_GetTick.
// Ojo: el rele deja el motor alimentado en reposo (ver RELE_CORTA_AL_ENERGIZAR),
// asi que el corte solo se mantiene mientras este firmware siga vivo sujetando
// PB6 en alto. Un reset devuelve el rele a reposo y realimenta el motor.
void Apagar_Y_Parpadear_Para_Siempre(){
  Stepper_Stop();                                   // cesa la ISR de TIM3: no mas pulsos STEP
  Driver_Power(false);
  arrancado = false;
  uint32_t t_blink = HAL_GetTick();
  while(1){
    // NO quitar: sin este refresco el IWDG resetearia el MCU, el rele volveria a
    // reposo y el motor se REALIMENTARIA. Aqui seguir vivo ES el corte.
    IWDG_Refresh();                       // halt intencional: seguimos vivos y refrescamos
    uint32_t now = HAL_GetTick();
    if(now - t_blink >= 100u){
      t_blink = now;
      HAL_GPIO_TogglePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin);
      LWS_Data_t lws = LWS_GetData();
      CAN_Send_DrivingDynamics1(&hfdcan1, lws.angle, G_SistemaCAN.angulo_deseado, Angulo_Motor_Centrado(), ESTADO_MOTOR_EMERGENCIA);
    }
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs){
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0) return;
  if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0,&RxHeader, RxData) != HAL_OK) return;

  // Discriminacion de bus: el LWS y los comandos de la uDV viven en FDCAN1
  // (es el bus por el que la direccion transmite 0x528 y calibra el LWS).
  // Ignorar trafico de FDCAN2/FDCAN3 para que una ID 0x520/0x521 ajena en otro
  // bus del coche no pueda arrancar el motor ni mandar un angulo.
  if (hfdcan->Instance != FDCAN1) return;

  // Numero de bytes de datos del frame. En RX el HAL deja RxHeader.DataLength
  // como el DLC crudo (0..15); para CAN clasico (<=8) coincide con los bytes.
  uint8_t len = (uint8_t)RxHeader.DataLength;

  // Cada módulo decide si el frame le pertenece
  //1. LWS
  if (LWS_ProcessFrame(RxHeader.Identifier, RxData, len)) {
      //LWS_PrintData();
  }
  //2. CAN_Direccion
  CAN_Process_IncomingFrame(RxHeader.Identifier, RxData, len);
}

float tiempo_seno = 0.0f;
float amplitud_seno = ANGULO_LIMITE_MOTOR;
float frecuencia_seno = 0.25f;
void Actualizar_Seno_Trayectoria(float dt_segundos) {
  float nueva_posicion = (amplitud_seno * sinf(2.0f * M_PI * frecuencia_seno * tiempo_seno));
  Ir_a_Grados(nueva_posicion);
  tiempo_seno += dt_segundos;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_TIM1_Init();
  MX_TIM16_Init();
  MX_FDCAN3_Init();
  MX_ADC3_Init();
  MX_I2C2_Init();
  MX_USB_DEVICE_Init();
  MX_CORDIC_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  CDC_Logger_Init();
  CAN_Bus_Init(&hfdcan1);
  CAN_Bus_Init(&hfdcan2);
  CAN_Bus_Init(&hfdcan3);

  // === Calibracion del LWS en CADA arranque (workflow simplificado) ========
  // El motor (servo iSV57T en modo posicion/pulsos) referencia su 0 a la
  // posicion del eje al energizarse: "olvida" el pasado en cada ciclo de
  // potencia (sin absoluto multivuelta, enable ON por defecto). Por eso NO
  // hace falta la calibracion de fin de carrera (topes + flash + barrido):
  // con el volante centrado fisicamente al encender, basta con re-cero del
  // sensor -- se resetea la config del LWS (CCW=5h) y se fija el nuevo 0
  // (CCW=3h) por CAN, igual que hacia la vieja rutina de calibracion.
  // IMPORTANTE: el operario DEBE dejar el volante RECTO antes de encender.
  // Los limites de angulo quedan en sus valores por defecto (ANGULO_LIMITE_*).
  // LWS_Calibrate ya confirma el re-cero contra el bit CAL del sensor (CAL=1,
  // angulo ~0) y devuelve HAL_ERROR si no cuaja, asi que su retorno es la
  // verificacion -- no hace falta re-sondear el angulo aqui.
  bool cal_ok = (LWS_Calibrate(&hfdcan1) == HAL_OK);
  // Difundir el resultado del re-cero a la uDV (0x528 byte 6), continuamente.
  CAN_Set_CalArranqueOk(cal_ok ? 1u : 0u);

  if(cal_ok){
    // Exito confirmado por el sensor: 20 parpadeos rapidos.
    for(int i=0; i<20; i++){
      HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
      Espera_ms(10);
      HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
      Espera_ms(20);
    }
  }else{
    // El sensor NO confirmo el cero: 5 parpadeos lentos. Se continua el
    // arranque igualmente; con LWS_Seguridad_Activa el gate de LWS_Sano()
    // ya impide homar/operar hasta que el sensor este sano y calibrado.
    printf("ARRANQUE: el LWS no confirmo el cero -- revisar sensor/bus\n");
    for(int i=0; i<5; i++){
      HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
      Espera_ms(300);
      HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
      Espera_ms(300);
    }
  }

  Stepper_Init();
  Driver_Power(false);

  // Calibracion de fin de carrera: NO se aplica al arranque (workflow
  // simplificado, ver arriba). Cal_Init() no se llama, asi que los limites
  // quedan en los valores por defecto y no dependen de ningun registro en
  // flash. El modo de fin de carrera sigue disponible bajo demanda por CAN
  // (0x522) y su estado se sigue difundiendo en 0x529 -- no se retira ningun
  // canal de comunicacion con la uDV.

  // Arrancar el watchdog tras la calibracion (que bloquea >2 s) y antes del
  // bucle: a partir de aqui un cuelgue con el motor energizado fuerza un reset.
  IWDG_Start();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  // Maquina de estados NO BLOQUEANTE: el bucle no usa HAL_Delay, asi que las
  // comprobaciones de seguridad corren en cada iteracion incluso durante el
  // homing y el recentrado. Los tiempos se miden con HAL_GetTick.
  uint32_t tiempoDyn=0;         // cadencia de 0x528 DrivingDynamics1 (100 Hz)
  uint32_t tiempoCal=0;         // cadencia de 0x529 CalStatus (20 Hz)
  uint32_t t_estado=0;          // sello de tiempo de entrada al estado actual (settle/homing/recentrado)
  float homing_grados=0.0f;     // angulo a cancelar, capturado al iniciar el homing
  EstadoDireccion_t estado = DIR_INACTIVO;
  while (1){
    CDC_Logger_Flush();
    IWDG_Refresh();                       // patea el watchdog (motor energizado -> el cuelgue provoca reset)
    //CAN_Bus_CheckErrors(&hfdcan1);

    uint32_t now = HAL_GetTick();

    // Consumir el comando de calibracion 0x522 (si lo hay). Solo se puede
    // iniciar con el motor inactivo y sin motor_start: la calibracion y la
    // operacion normal son mutuamente excluyentes.
    uint8_t cal_cmd = G_SistemaCAN.cal_cmd;
    if(cal_cmd != 0){
      G_SistemaCAN.cal_cmd = 0;
      if(cal_cmd == CAL_CMD_INICIAR){
        if(!Cal_Activa() && estado == DIR_INACTIVO && G_SistemaCAN.motor_start != MOTOR_CMD_ON){
          Cal_Iniciar(now);
        }else{
          printf("CAL: 0x522 rechazado (motor activo o calibracion en curso)\n");
        }
      }else if(cal_cmd == CAL_CMD_ABORTAR){
        Cal_Abortar();
      }
    }

    if(Cal_Activa()){
      // Modo calibracion: gestiona el driver y el movimiento el mismo; la
      // supervision normal no corre (el volante debe poder superar los
      // limites al buscar los topes). Abortable por 0x522=2 y por timeout.
      Cal_Tick(now);
    }else if(G_SistemaCAN.motor_start != MOTOR_CMD_ON){
      // motor_start != 1 (0, 2, o cualquier otro byte): parada limpia y NO de
      // emergencia -- no requiere reset fisico, re-homing al reactivar con 0x520=1.
      // Motor desactivado: parada limpia desde cualquier estado y re-homing al reactivar.
      if(estado != DIR_INACTIVO){
        Stepper_Stop();
        arrancado=false;
        estado = DIR_INACTIVO;
      }
      Driver_Power(false);
    }else{
      switch(estado){
        case DIR_INACTIVO:
          // Iniciar arranque solo con LWS sano; sin el, no se puede homar.
          // (LWS_Seguridad_Activa=false salta este requisito -- solo para banco sin sensor.)
          if(!LWS_Seguridad_Activa || LWS_Sano()){
            LWS_Data_t lws = LWS_GetData();
            // Volante fuera del limite blando: el motor no puede centrarlo -> fallo.
            if(lws.angle > angulo_limite_motor || lws.angle < -angulo_limite_motor){
              FALLO_EMERGENCIA("Arranque abortado: volante fuera del limite");
            }
            Driver_Power(true);                                // dar potencia al driver (rele K1)
            Stepper_ResetPos();                                // referencia de homing limpia
            offset = 0.0f;
            homing_grados = -lws.angle;
            t_estado = now;
            estado = DIR_SETTLE;
          }else{
            Driver_Power(false);
          }
          break;

        case DIR_SETTLE:
          // Espera de asentamiento del driver antes de mover (no bloqueante).
          if(LWS_Seguridad_Activa && !LWS_Sano()) FALLO_EMERGENCIA("LWS no sano en settle");
          if(ckear_angulo_max()) FALLO_EMERGENCIA("Angulo de emergencia excedido en settle");
          if(now - t_estado >= HOMING_SETTLE_MS){
            Ir_a_Grados(homing_grados);   // mover a cancelar el angulo del volante
            t_estado = now;
            estado = DIR_HOMING;
          }
          break;

        case DIR_HOMING:
          // Esperar (no bloqueante) a que el motor alcance el centro.
          if(LWS_Seguridad_Activa && !LWS_Sano()) FALLO_EMERGENCIA("LWS no sano en homing");
          if(ckear_angulo_max()) FALLO_EMERGENCIA("Angulo de emergencia excedido en homing");
          if(now - t_estado > HOMING_TIMEOUT_MS){
            FALLO_EMERGENCIA("Homing sin exito");
          }
          if(!Stepper_Moviendose()){
            offset = homing_grados;        // fijar el centro logico
            arrancado = true;
            CAN_MarcarComandoFresco();     // ventana completa para el primer comando uDV
            printf("Homing terminado\n");
            estado = DIR_OPERATIVO;
          }
          break;

        case DIR_OPERATIVO:
          // Supervision de seguridad en cada iteracion (motor homado y en marcha).
          if(LWS_Seguridad_Activa && !LWS_Sano()){          // LWS caido/sin calibrar/no vigente
            FALLO_EMERGENCIA("LWS no disponible en marcha");
          }
          if(CAN_ComandoExpirado()){       // uDV muerta / silencio
            FALLO_EMERGENCIA("Comando uDV expirado");
          }
          if(ckear_angulo_max()){          // angulo de emergencia
            FALLO_EMERGENCIA("Angulo de emergencia excedido");
          }
          if(motor_lws_diverge()){         // perdida de pasos sostenida
            FALLO_EMERGENCIA("Divergencia motor/LWS sostenida");
          }
#if BENCH_STUB_EMERGENCIA
          // Recentrado stubbeado: acaba en corte absoluto, asi que en banco se
          // avisa y se sigue trackeando el angulo deseado sin cambiar de estado.
          if(angulo_supera_recentrado()) Stub_Aviso_Emergencia("Angulo de recentrado excedido");
          Ir_a_Grados(G_SistemaCAN.angulo_deseado);
#else
          if(angulo_supera_recentrado()){  // pasar a recentrado antes de apagar
            printf("Angulo de recentrado excedido, volviendo a 0 grados\n");
            Ir_a_Grados(0);
            t_estado = now;
            estado = DIR_RECENTRANDO;
          }else{
            Ir_a_Grados(G_SistemaCAN.angulo_deseado);   // seguir el angulo deseado
          }
#endif
          break;

        case DIR_RECENTRANDO:
          // Intento no bloqueante de volver a 0; luego corte absoluto en cualquier caso.
          // (Con BENCH_STUB_EMERGENCIA=1 este estado es inalcanzable: la
          // transicion desde DIR_OPERATIVO esta suprimida.)
          if(ckear_angulo_max()) FALLO_EMERGENCIA("Angulo de emergencia excedido en recentrado");
          if(!Stepper_Moviendose() || now - t_estado > RECENTRADO_TIMEOUT_MS){
            FALLO_EMERGENCIA("Recentrado terminado");
          }
          break;
      }
    }

    // Unico LED gobernable por el MCU en la placa (U5). Fuera del bucle lo usan
    // el parpadeo de resultado del re-cero del LWS y el del corte absoluto; no
    // se solapan con este porque ninguno de los dos vuelve al bucle.
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, Stepper_Moviendose() ? GPIO_PIN_SET : GPIO_PIN_RESET);

    // Enviar 0x528 (DrivingDynamics1) a la uDV a 100 Hz (10 ms). El LWS emite
    // 0x2B0 a 100 Hz y la uDV publica steering_angle a 100 Hz, asi que enviar a
    // 100 Hz lleva medidas frescas y evita que la uDV repita (ZOH) 5x el valor.
    if (now - tiempoDyn >= 10) {
        tiempoDyn = now;
        LWS_Data_t lws = LWS_GetData();
        int8_t estado_motor = Cal_Activa() ? ESTADO_MOTOR_CALIBRANDO
                            : (estado != DIR_INACTIVO) ? ESTADO_MOTOR_ON : ESTADO_MOTOR_OFF;
        CAN_Send_DrivingDynamics1(&hfdcan1, lws.angle, G_SistemaCAN.angulo_deseado, Angulo_Motor_Centrado(), estado_motor);
    }

    // 0x529 (CalStatus) sigue a 20 Hz (50 ms): es estado de calibracion, no
    // telemetria de control, y no necesita 100 Hz. Se emite siempre (no solo
    // durante la calibracion) para que el resultado/fallo quede visible aunque
    // el modo ya haya terminado.
    if (now - tiempoCal >= 50) {
        tiempoCal = now;
        CAN_Send_CalStatus(&hfdcan1, (uint8_t)Cal_Fase(), (uint8_t)Cal_Error(),
                           Cal_Centro(), Cal_SemirrangoUtil(), angulo_limite_motor);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 32;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC3_Init(void)
{

  /* USER CODE BEGIN ADC3_Init 0 */

  /* USER CODE END ADC3_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC3_Init 1 */

  /* USER CODE END ADC3_Init 1 */

  /** Common config
  */
  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.DataAlign = ADC3_DATAALIGN_RIGHT;
  hadc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc3.Init.LowPowerAutoWait = DISABLE;
  hadc3.Init.ContinuousConvMode = DISABLE;
  hadc3.Init.NbrOfConversion = 1;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc3.Init.DMAContinuousRequests = DISABLE;
  hadc3.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc3.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc3.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc3.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc3.Init.OversamplingMode = DISABLE;
  hadc3.Init.Oversampling.Ratio = ADC3_OVERSAMPLING_RATIO_2;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC3_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSign = ADC3_OFFSET_SIGN_NEGATIVE;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC3_Init 2 */

  /* USER CODE END ADC3_Init 2 */

}

/**
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */

  /* USER CODE END CORDIC_Init 2 */

}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */
  /* Sobre AutoRetransmission = DISABLE (abajo, valor generado desde el .ioc):
   * TX single-shot. 0x528/0x529 son telemetria periodica, asi que una trama
   * perdida la sustituye la siguiente (<=10 ms). Con retransmision ON, una
   * trama sin ACK (peer ausente al arranque / fallo de bus) se reintenta para
   * siempre, llena la TX FIFO de 32 slots (observado: PSR error-passive, TXFQS
   * TFQF=1) y a partir de ahi se descarta toda trama nueva. Igual que
   * FDCAN2/FDCAN3 y que el peer de la uDV.
   * Este comentario vive aqui, en USER CODE, porque CubeMX borra lo que se
   * escriba entre las asignaciones generadas. */
  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 6;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 5;
  hfdcan1.Init.NominalTimeSeg2 = 2;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.MessageRAMOffset = 0;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 1;
  hfdcan1.Init.RxFifo0ElmtsNbr = 32;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxFifo1ElmtsNbr = 32;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxBuffersNbr = 0;
  hfdcan1.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.TxEventsNbr = 0;
  hfdcan1.Init.TxBuffersNbr = 0;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 32;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief FDCAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN2_Init(void)
{

  /* USER CODE BEGIN FDCAN2_Init 0 */

  /* USER CODE END FDCAN2_Init 0 */

  /* USER CODE BEGIN FDCAN2_Init 1 */

  /* USER CODE END FDCAN2_Init 1 */
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan2.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan2.Init.AutoRetransmission = DISABLE;
  hfdcan2.Init.TransmitPause = DISABLE;
  hfdcan2.Init.ProtocolException = DISABLE;
  hfdcan2.Init.NominalPrescaler = 6;
  hfdcan2.Init.NominalSyncJumpWidth = 1;
  hfdcan2.Init.NominalTimeSeg1 = 5;
  hfdcan2.Init.NominalTimeSeg2 = 2;
  hfdcan2.Init.DataPrescaler = 1;
  hfdcan2.Init.DataSyncJumpWidth = 1;
  hfdcan2.Init.DataTimeSeg1 = 1;
  hfdcan2.Init.DataTimeSeg2 = 1;
  hfdcan2.Init.MessageRAMOffset = 387;
  hfdcan2.Init.StdFiltersNbr = 1;
  hfdcan2.Init.ExtFiltersNbr = 1;
  hfdcan2.Init.RxFifo0ElmtsNbr = 16;
  hfdcan2.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxFifo1ElmtsNbr = 16;
  hfdcan2.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxBuffersNbr = 0;
  hfdcan2.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.TxEventsNbr = 0;
  hfdcan2.Init.TxBuffersNbr = 0;
  hfdcan2.Init.TxFifoQueueElmtsNbr = 32;
  hfdcan2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan2.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN2_Init 2 */

  /* USER CODE END FDCAN2_Init 2 */

}

/**
  * @brief FDCAN3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN3_Init(void)
{

  /* USER CODE BEGIN FDCAN3_Init 0 */

  /* USER CODE END FDCAN3_Init 0 */

  /* USER CODE BEGIN FDCAN3_Init 1 */

  /* USER CODE END FDCAN3_Init 1 */
  hfdcan3.Instance = FDCAN3;
  hfdcan3.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan3.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan3.Init.AutoRetransmission = DISABLE;
  hfdcan3.Init.TransmitPause = DISABLE;
  hfdcan3.Init.ProtocolException = DISABLE;
  hfdcan3.Init.NominalPrescaler = 6;
  hfdcan3.Init.NominalSyncJumpWidth = 1;
  hfdcan3.Init.NominalTimeSeg1 = 5;
  hfdcan3.Init.NominalTimeSeg2 = 2;
  hfdcan3.Init.DataPrescaler = 1;
  hfdcan3.Init.DataSyncJumpWidth = 1;
  hfdcan3.Init.DataTimeSeg1 = 1;
  hfdcan3.Init.DataTimeSeg2 = 1;
  hfdcan3.Init.MessageRAMOffset = 646;
  hfdcan3.Init.StdFiltersNbr = 1;
  hfdcan3.Init.ExtFiltersNbr = 1;
  hfdcan3.Init.RxFifo0ElmtsNbr = 16;
  hfdcan3.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan3.Init.RxFifo1ElmtsNbr = 16;
  hfdcan3.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan3.Init.RxBuffersNbr = 0;
  hfdcan3.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan3.Init.TxEventsNbr = 0;
  hfdcan3.Init.TxBuffersNbr = 0;
  hfdcan3.Init.TxFifoQueueElmtsNbr = 32;
  hfdcan3.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan3.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN3_Init 2 */

  /* USER CODE END FDCAN3_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x10B0DCFB;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 191;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM16 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM16_Init(void)
{

  /* USER CODE BEGIN TIM16_Init 0 */

  /* USER CODE END TIM16_Init 0 */

  /* USER CODE BEGIN TIM16_Init 1 */

  /* USER CODE END TIM16_Init 1 */
  htim16.Instance = TIM16;
  htim16.Init.Prescaler = 528;
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = 10000 - 1;
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim16.Init.RepetitionCounter = 0;
  htim16.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM16_Init 2 */

  /* USER CODE END TIM16_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NRF24_CE_GPIO_Port, NRF24_CE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, NRF24_CS_Pin|DIR_Pin|RELE_DRIVER_Pin|LED_STATUS_Pin
                          |NC_PB9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, OK_STATUS_Pin|ERR_STATUS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA5 PA6 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : NRF24_IRQ_Pin */
  GPIO_InitStruct.Pin = NRF24_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(NRF24_IRQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : NRF24_CE_Pin */
  GPIO_InitStruct.Pin = NRF24_CE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(NRF24_CE_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : NRF24_CS_Pin DIR_Pin RELE_DRIVER_Pin LED_STATUS_Pin
                           NC_PB9_Pin */
  GPIO_InitStruct.Pin = NRF24_CS_Pin|DIR_Pin|RELE_DRIVER_Pin|LED_STATUS_Pin
                          |NC_PB9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : OK_STATUS_Pin ERR_STATUS_Pin */
  GPIO_InitStruct.Pin = OK_STATUS_Pin|ERR_STATUS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : DS18B20_REFRI_Pin */
  GPIO_InitStruct.Pin = DS18B20_REFRI_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(DS18B20_REFRI_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PG11 PG12 */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF4_USART10;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN_Pin */
  GPIO_InitStruct.Pin = BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BTN_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  // BTN (PB8): el pull-up de arriba (generado desde el .ioc) es obligatorio --
  // SW1 cortocircuita el pin contra GND sin resistencia serie, asi que el boton
  // es activo en bajo y el pin NUNCA debe configurarse como salida.
  //
  // El nivel que CubeMX deja arriba es "pin a 0", que NO equivale a "motor sin
  // potencia": eso depende del cableado del rele (ver RELE_CORTA_AL_ENERGIZAR).
  // Asegurar el corte en cuanto el pin ya es una salida.
  Driver_Power(false);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
