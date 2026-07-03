#include "lws_sensor.h"
#include <stdio.h>

#define LWS_CAN_ID_STATUS  0x2B0
#define LWS_CAN_ID_CONFIG  0x7C0

static LWS_Data_t lws_data = {0};
static volatile uint32_t lws_last_rx_ms = 0;   // sello de tiempo del ultimo 0x2B0
static volatile uint8_t  lws_visto = 0;        // 1 tras recibir el primer frame

// Espera activa por HAL_GetTick (sin HAL_Delay). Solo se usa en LWS_Calibrate,
// que es una rutina interactiva de arranque previa al bucle de control.
static void lws_espera_ms(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < ms) { /* spin */ }
}

static HAL_StatusTypeDef LWS_SendCCW(FDCAN_HandleTypeDef *hfdcan,
                                      uint8_t ccw_value)
{
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[2] = {0};

    TxHeader.Identifier          = LWS_CAN_ID_CONFIG;
    TxHeader.IdType              = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType         = FDCAN_DATA_FRAME;
    TxHeader.DataLength          = FDCAN_DLC_BYTES_2;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch       = FDCAN_BRS_OFF;
    TxHeader.FDFormat             = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker       = 0;

    TxData[0] = ccw_value & 0x07;
    TxData[1] = 0x00;

    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TxData);
}

uint8_t LWS_ProcessFrame(uint32_t can_id, uint8_t *data, uint8_t len)
{
    if (can_id != LWS_CAN_ID_STATUS) return 0;
    // Se leen los bytes 0..3: rechazar frames mas cortos para no reconstruir
    // el angulo/estado a partir de bytes residuales de un frame anterior.
    if (len < 4) return 0;

    // Status (byte 3)
    uint8_t status   = data[3];
    lws_data.ok          = (status >> 0) & 0x01;
    lws_data.calibrated  = (status >> 1) & 0x01;
    lws_data.trimmed     = (status >> 2) & 0x01;

    // Ángulo (bytes 0-1, Little Endian, int16, resolución 0.1°)
    uint16_t raw_u       = ((uint16_t)data[1] << 8) | data[0];
    int16_t  raw_angle   = (int16_t)raw_u;
    lws_data.angle_valid = (raw_u != 0x7FFF);
    lws_data.angle       = lws_data.angle_valid ? raw_angle * 0.1f : 0.0f;

    // Velocidad (byte 2, int8, resolución 4°/s)
    lws_data.speed_valid = (data[2] != 0xFF);
    lws_data.speed       = lws_data.speed_valid ? (int8_t)data[2] * 4.0f : 0.0f;

    lws_last_rx_ms = HAL_GetTick();
    lws_visto      = 1;
    return 1;
}

bool LWS_Fresca(void)
{
    // Sin ningun frame recibido todavia => no vigente (fail-safe).
    if (!lws_visto) return false;
    return (HAL_GetTick() - lws_last_rx_ms) < LWS_TIMEOUT_MS;
}

bool LWS_Sano(void)
{
    return lws_data.angle_valid && lws_data.calibrated && LWS_Fresca();
}

HAL_StatusTypeDef LWS_Calibrate(FDCAN_HandleTypeDef *hfdcan)
{
    printf("=== Calibracion LWS: pon el volante RECTO ===\r\n");
    lws_espera_ms(2000);

    if (LWS_SendCCW(hfdcan, 0x05) != HAL_OK) {
        printf("ERROR: CCW=0x05 (reset cal)\r\n");
        return HAL_ERROR;
    }
    printf("1/2: Reset calibracion OK\r\n");
    lws_espera_ms(200);

    if (LWS_SendCCW(hfdcan, 0x03) != HAL_OK) {
        printf("ERROR: CCW=0x03 (set zero)\r\n");
        return HAL_ERROR;
    }
    printf("2/2: Cero fijado OK\r\n");
    printf("=== Calibracion completada ===\r\n");

    return HAL_OK;
}

LWS_Data_t LWS_GetData(void)
{
    return lws_data;
}

void LWS_PrintData(void)
{
    printf("--- LWS ---\r\n");

    if (lws_data.angle_valid)
        printf("Angulo:    %c%d.%d grados\r\n",
               lws_data.angle < 0 ? '-' : '+',
               (int)( lws_data.angle < 0 ? -lws_data.angle : lws_data.angle),
               (int)((lws_data.angle < 0 ? -lws_data.angle : lws_data.angle) * 10) % 10);
    else
        printf("Angulo:    NO VALIDO\r\n");

    if (lws_data.speed_valid)
        printf("Velocidad: %c%d grados/s\r\n",
               lws_data.speed < 0 ? '-' : '+',
               (int)(lws_data.speed < 0 ? -lws_data.speed : lws_data.speed));
    else
        printf("Velocidad: NO VALIDA\r\n");

    printf("Status: OK=%d CAL=%d TRIM=%d\r\n",
           lws_data.ok, lws_data.calibrated, lws_data.trimmed);
    printf("-----------\r\n");
}