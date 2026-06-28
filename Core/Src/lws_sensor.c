#include "lws_sensor.h"
#include <stdio.h>

#define LWS_CAN_ID_STATUS  0x2B0
#define LWS_CAN_ID_CONFIG  0x7C0

static LwsData lwsData = {0};

static HAL_StatusTypeDef lwsSendCcw(FDCAN_HandleTypeDef *hfdcan,
                                    uint8_t ccwValue)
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

    TxData[0] = ccwValue & 0x07;
    TxData[1] = 0x00;

    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TxData);
}

uint8_t lwsProcessFrame(uint32_t canId, uint8_t *data)
{
    if (canId != LWS_CAN_ID_STATUS) return 0;

    // Status (byte 3)
    uint8_t status      = data[3];
    lwsData.ok          = (status >> 0) & 0x01;
    lwsData.calibrated  = (status >> 1) & 0x01;
    lwsData.trimmed     = (status >> 2) & 0x01;

    // Angle (bytes 0-1, little endian, int16, 0.1 deg resolution)
    uint16_t rawU       = ((uint16_t)data[1] << 8) | data[0];
    int16_t  rawAngle   = (int16_t)rawU;
    lwsData.angleValid  = (rawU != 0x7FFF);
    lwsData.angle       = lwsData.angleValid ? rawAngle * 0.1f : 0.0f;

    // Speed (byte 2, int8, 4 deg/s resolution)
    lwsData.speedValid  = (data[2] != 0xFF);
    lwsData.speed       = lwsData.speedValid ? (int8_t)data[2] * 4.0f : 0.0f;

    return 1;
}

HAL_StatusTypeDef lwsCalibrate(FDCAN_HandleTypeDef *hfdcan)
{
    printf("=== LWS calibration: keep the wheel STRAIGHT ===\r\n");
    HAL_Delay(2000);

    if (lwsSendCcw(hfdcan, 0x05) != HAL_OK) {
        printf("ERROR: CCW=0x05 (reset cal)\r\n");
        return HAL_ERROR;
    }
    printf("1/2: calibration reset OK\r\n");
    HAL_Delay(200);

    if (lwsSendCcw(hfdcan, 0x03) != HAL_OK) {
        printf("ERROR: CCW=0x03 (set zero)\r\n");
        return HAL_ERROR;
    }
    printf("2/2: zero locked in OK\r\n");
    printf("=== calibration done ===\r\n");

    return HAL_OK;
}

LwsData lwsGetData(void)
{
    return lwsData;
}

void lwsPrintData(void)
{
    printf("--- LWS ---\r\n");

    if (lwsData.angleValid)
        printf("Angle:     %+.1f deg\r\n", lwsData.angle);
    else
        printf("Angle:     INVALID\r\n");

    if (lwsData.speedValid)
        printf("Speed:     %+.0f deg/s\r\n", lwsData.speed);
    else
        printf("Speed:     INVALID\r\n");

    printf("Status: OK=%d CAL=%d TRIM=%d\r\n",
           lwsData.ok, lwsData.calibrated, lwsData.trimmed);
    printf("-----------\r\n");
}
