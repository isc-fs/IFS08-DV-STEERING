#ifndef COMUNICACION_DIRECCION_H
#define COMUNICACION_DIRECCION_H

#include "main.h"

#define CAN_ID_MOTOR_CTRL              0x10
#define CAN_ID_ANGLE_CMD               0x20
#define CAN_ID_DV_DRIVING_DYNAMICS_1   0x500

typedef struct {
    uint8_t motorStart;
    float   desiredAngle;   // stored as float for easy use in app code
} CanSystem;

extern CanSystem gCanSystem;

/* --- TX helpers --- */
HAL_StatusTypeDef canSendMotorStart(FDCAN_HandleTypeDef *hfdcan, uint8_t state);
HAL_StatusTypeDef canSendDesiredAngle(FDCAN_HandleTypeDef *hfdcan, float angle);
void canSendDrivingDynamics1(FDCAN_HandleTypeDef *hfdcan, float steerActual, float steerTarget);

/* --- RX --- */
void canProcessIncomingFrame(uint32_t identifier, uint8_t *data);

#endif


/*

#include "comunicacion_direccion.h"

// Usage example:
canSendMotorStart(&hfdcan1, 1);        // start
canSendDesiredAngle(&hfdcan1, 180);    // go to 180 degrees


*/
