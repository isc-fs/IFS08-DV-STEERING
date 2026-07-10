#include "comunicacion_direccion.h"
#include "main.h"

CAN_Sistema_t G_SistemaCAN = {0, 0.0f, 0};

static volatile uint32_t cmd_last_rx_ms = 0;   // sello de tiempo del ultimo 0x520/0x521
static volatile uint8_t  cmd_visto      = 0;   // 1 tras recibir el primer comando

// Resultado del re-cero del LWS en el arranque; se difunde en 0x528 byte 6.
// Arranca en 0 (no calibrado) hasta que el arranque confirme el re-cero.
static volatile uint8_t  cal_arranque_ok = 0;

void CAN_Set_CalArranqueOk(uint8_t ok) {
    cal_arranque_ok = ok ? 1u : 0u;
}

// Satura el angulo (en 0.5 deg/bit) al rango de int8 antes del cast, para que
// un angulo grande no se envuelva y cambie de signo en la telemetria 0x528.
static uint8_t Empaqueta_Angulo_HalfDeg(float grados) {
    float escalado = grados * 2.0f;
    if (escalado >  127.0f) escalado =  127.0f;
    else if (escalado < -128.0f) escalado = -128.0f;
    return (uint8_t)(int8_t)escalado;
}

static void Prepare_TxHeader(FDCAN_TxHeaderTypeDef *pHeader, uint32_t id, uint32_t dlc) {
    pHeader->Identifier = id;
    pHeader->IdType = FDCAN_STANDARD_ID;
    pHeader->TxFrameType = FDCAN_DATA_FRAME;
    pHeader->DataLength = dlc;
    pHeader->ErrorStateIndicator = FDCAN_ESI_PASSIVE;
    pHeader->BitRateSwitch = FDCAN_BRS_OFF;
    pHeader->FDFormat = FDCAN_CLASSIC_CAN;
    pHeader->TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    pHeader->MessageMarker = 0;
}

HAL_StatusTypeDef CAN_Send_MotorStart(FDCAN_HandleTypeDef *hfdcan, uint8_t state) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t data[1] = {state};
    Prepare_TxHeader(&TxHeader, CAN_ID_MOTOR_CTRL, FDCAN_DLC_BYTES_1);
    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

HAL_StatusTypeDef CAN_Send_DesiredAngle(FDCAN_HandleTypeDef *hfdcan, float angle) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t data[4];
    
    // Escalamos: -720.55 -> -72055
    int32_t scaled_angle = (int32_t)(angle * 100.0f);
    
    Prepare_TxHeader(&TxHeader, CAN_ID_ANGULO_CMD, FDCAN_DLC_BYTES_4);
    
    // Descomponemos el int32 en 4 bytes (Little Endian)
    data[0] = (uint8_t)(scaled_angle & 0xFF);
    data[1] = (uint8_t)((scaled_angle >> 8) & 0xFF);
    data[2] = (uint8_t)((scaled_angle >> 16) & 0xFF);
    data[3] = (uint8_t)((scaled_angle >> 24) & 0xFF);

    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

void CAN_Send_DrivingDynamics1(FDCAN_HandleTypeDef *hfdcan, float steer_actual, float steer_target, float steer_motor, int8_t estado_motor) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t data[8] = {0};

    // Los tres angulos llegan en HARDWARE (lws.angle, angulo_deseado,
    // Angulo_Motor_Centrado); se cruzan a LOGICO aqui, en el unico punto de
    // empaquetado, para que la uDV/dashboard los vean en el convenio intuitivo
    // (positivo = derecha). Los tres a la vez -> el tablero queda coherente.
    // bit 16-23: Steering_angle_actual (LWS), signed, escala 0.5 deg/bit
    data[2] = Empaqueta_Angulo_HalfDeg(Hardware_a_Logico(steer_actual));
    // bit 24-31: Steering_angle_target, signed, escala 0.5 deg/bit
    data[3] = Empaqueta_Angulo_HalfDeg(Hardware_a_Logico(steer_target));
    // bit 32-39: Steering_angle_motor (stepper), signed, escala 0.5 deg/bit
    data[4] = Empaqueta_Angulo_HalfDeg(Hardware_a_Logico(steer_motor));
    // bit 40-47: Estado motor, signed: ESTADO_MOTOR_OFF/ON/EMERGENCIA
    data[5] = (uint8_t)estado_motor;
    // bit 48-55: calibracion de arranque OK (re-cero del LWS confirmado)
    data[6] = cal_arranque_ok;

    Prepare_TxHeader(&TxHeader, CAN_ID_DV_DRIVING_DYNAMICS_1, FDCAN_DLC_BYTES_8);
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

// int16 LE a 0.1 deg/bit, saturado (los angulos de calibracion superan el
// rango del empaquetado int8 x0.5 del 0x528).
static void Empaqueta_Angulo_DeciDeg(uint8_t *dst, float grados) {
    float escalado = grados * 10.0f;
    if (escalado >  32767.0f) escalado =  32767.0f;
    else if (escalado < -32768.0f) escalado = -32768.0f;
    int16_t raw = (int16_t)escalado;
    dst[0] = (uint8_t)(raw & 0xFF);
    dst[1] = (uint8_t)((raw >> 8) & 0xFF);
}

void CAN_Send_CalStatus(FDCAN_HandleTypeDef *hfdcan, uint8_t fase, uint8_t error, float centro, float semirrango, float limite) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t data[8] = {0};

    data[0] = fase;
    data[1] = error;
    Empaqueta_Angulo_DeciDeg(&data[2], centro);
    Empaqueta_Angulo_DeciDeg(&data[4], semirrango);
    Empaqueta_Angulo_DeciDeg(&data[6], limite);

    Prepare_TxHeader(&TxHeader, CAN_ID_CAL_STATUS, FDCAN_DLC_BYTES_8);
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

void CAN_Process_IncomingFrame(uint32_t identifier, uint8_t *data, uint8_t len) {
    switch (identifier) {
        case CAN_ID_MOTOR_CTRL:
            if (len < 1) return;               // frame corto: no es un comando valido
            G_SistemaCAN.motor_start = data[0];
            cmd_last_rx_ms = HAL_GetTick();
            cmd_visto      = 1;
            break;

        case CAN_ID_ANGULO_CMD: {
            if (len < 1) return;               // acepta 1-8 bytes; faltantes se tratan como 0
            // Bytes ausentes (len<4) se rellenan a 0 en vez de leerse de data[],
            // que es un buffer compartido con el frame anterior -- leerlos
            // directamente colaria bytes obsoletos de un comando previo.
            uint32_t b0 = data[0];
            uint32_t b1 = (len > 1) ? data[1] : 0;
            uint32_t b2 = (len > 2) ? data[2] : 0;
            uint32_t b3 = (len > 3) ? data[3] : 0;
            // Recomponemos el int32_t (cast a uint32_t antes de desplazar para
            // evitar UB por desbordamiento de shift sobre int con signo).
            int32_t raw = (int32_t)(b0 | (b1 << 8) | (b2 << 16) | (b3 << 24));
            // Devolvemos los decimales y cruzamos de LOGICO (uDV) a HARDWARE:
            // a partir de aqui angulo_deseado es un valor del dominio H, asi
            // que Ir_a_Grados mueve el motor en el sentido fisico correcto sin
            // tocar Ir_a_Grados ni el bucle interno (ver SENTIDO_DIRECCION).
            G_SistemaCAN.angulo_deseado = Logico_a_Hardware((float)raw / 100.0f);
            cmd_last_rx_ms = HAL_GetTick();
            cmd_visto      = 1;
            break;
        }

        case CAN_ID_CAL_CMD:
            if (len < 1) return;
            // Solo se anota: el bucle de main lo consume y gatea (la
            // calibracion solo puede iniciarse con el motor inactivo).
            G_SistemaCAN.cal_cmd = data[0];
            break;
    }
}

bool CAN_ComandoExpirado(void) {
    if (!cmd_visto) return false;
    return (HAL_GetTick() - cmd_last_rx_ms) > CMD_TIMEOUT_MS;
}

void CAN_MarcarComandoFresco(void) {
    cmd_last_rx_ms = HAL_GetTick();
    cmd_visto      = 1;
}