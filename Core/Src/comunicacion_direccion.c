#include "comunicacion_direccion.h"
#include "main.h"

CanSystem gCanSystem = {0, 0.0f};

static void prepareTxHeader(FDCAN_TxHeaderTypeDef *pHeader, uint32_t id, uint32_t dlc) {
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

HAL_StatusTypeDef canSendMotorStart(FDCAN_HandleTypeDef *hfdcan, uint8_t state) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t data[1] = {state};
    prepareTxHeader(&TxHeader, CAN_ID_MOTOR_CTRL, FDCAN_DLC_BYTES_1);
    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

HAL_StatusTypeDef canSendDesiredAngle(FDCAN_HandleTypeDef *hfdcan, float angle) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t data[4];

    // Scale: -720.55 -> -72055
    int32_t scaledAngle = (int32_t)(angle * 100.0f);

    prepareTxHeader(&TxHeader, CAN_ID_ANGLE_CMD, FDCAN_DLC_BYTES_4);

    // Split the int32 into 4 bytes (little endian)
    data[0] = (uint8_t)(scaledAngle & 0xFF);
    data[1] = (uint8_t)((scaledAngle >> 8) & 0xFF);
    data[2] = (uint8_t)((scaledAngle >> 16) & 0xFF);
    data[3] = (uint8_t)((scaledAngle >> 24) & 0xFF);

    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

void canSendDrivingDynamics1(FDCAN_HandleTypeDef *hfdcan, float steerActual, float steerTarget) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t data[8] = {0};

    // bits 16-23: Steering_angle_actual, signed, 0.5 deg/bit
    data[2] = (uint8_t)(int8_t)(steerActual * 2.0f);
    // bits 24-31: Steering_angle_target, signed, 0.5 deg/bit
    data[3] = (uint8_t)(int8_t)(steerTarget * 2.0f);

    prepareTxHeader(&TxHeader, CAN_ID_DV_DRIVING_DYNAMICS_1, FDCAN_DLC_BYTES_8);
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

void canProcessIncomingFrame(uint32_t identifier, uint8_t *data) {
    switch (identifier) {
        case CAN_ID_MOTOR_CTRL:
            gCanSystem.motorStart = data[0];
            break;

        case CAN_ID_ANGLE_CMD: {
            // Reassemble the int32_t
            int32_t raw = (int32_t)(data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24));
            // Restore the decimals
            gCanSystem.desiredAngle = (float)raw / 100.0f;
            break;
        }
    }
}
