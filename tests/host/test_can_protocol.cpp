/* test_can_protocol.cpp
 *
 * Exhaustively exercises canProcessIncomingFrame against the two
 * CAN IDs the steering controller listens to:
 *   0x10 (CAN_ID_MOTOR_CTRL)  — 1 byte: motorStart
 *   0x20 (CAN_ID_ANGLE_CMD)   — 4 bytes int32 LE × 0.01 deg
 *
 * Coverage:
 *   T1  motorStart = 1
 *   T2  motorStart = 0
 *   T3  every motor byte value 0x00..0xFF (256 cases — exhaustive)
 *   T4  +45.67 deg
 *   T5  -90 deg
 *   T6  large positive (+1234.56 deg)
 *   T7  large negative (-1234.56 deg)
 *   T8  angle sweep -1000..+1000 deg in 1 deg steps with round-trip
 *   T9  zero angle (4 zero bytes)
 *   T10 endianness: a unique byte pattern with each byte distinct
 *   T11 unknown CAN ID leaves global state untouched
 */

#include <cstdint>
#include <cstdio>
#include <cmath>

extern "C" {
    #include "comunicacion_direccion.h"
}

static int failures = 0;

#define EXPECT_EQ_INT(actual, expected, label) do { \
    long long _a = (long long)(actual); \
    long long _e = (long long)(expected); \
    if (_a != _e) { \
        std::fprintf(stderr, "FAIL %s: expected %lld, got %lld\n", \
                     (label), _e, _a); \
        ++failures; \
    } \
} while (0)

#define EXPECT_NEAR(actual, expected, eps, label) do { \
    double _a = (double)(actual); \
    double _e = (double)(expected); \
    if (std::fabs(_a - _e) > (eps)) { \
        std::fprintf(stderr, "FAIL %s: expected %.4f +/- %.4f, got %.4f\n", \
                     (label), _e, (double)(eps), _a); \
        ++failures; \
    } \
} while (0)

static void packAngle(uint8_t out[4], float deg)
{
    int32_t scaled = (int32_t)(deg * 100.0f);
    out[0] = (uint8_t)( scaled        & 0xFF);
    out[1] = (uint8_t)((scaled >>  8) & 0xFF);
    out[2] = (uint8_t)((scaled >> 16) & 0xFF);
    out[3] = (uint8_t)((scaled >> 24) & 0xFF);
}

int main()
{
    uint8_t data[8];

    /* T1, T2 baseline */
    data[0] = 1; canProcessIncomingFrame(CAN_ID_MOTOR_CTRL, data);
    EXPECT_EQ_INT(gCanSystem.motorStart, 1, "T1 motorStart=1");
    data[0] = 0; canProcessIncomingFrame(CAN_ID_MOTOR_CTRL, data);
    EXPECT_EQ_INT(gCanSystem.motorStart, 0, "T2 motorStart=0");

    /* T3 every motor byte value 0x00..0xFF (exhaustive) */
    for (int b = 0; b <= 0xFF; ++b) {
        data[0] = (uint8_t)b;
        canProcessIncomingFrame(CAN_ID_MOTOR_CTRL, data);
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "T3 motorByte=0x%02X", (uint8_t)b);
        EXPECT_EQ_INT(gCanSystem.motorStart, b, lbl);
    }

    /* T4, T5 baseline angles */
    packAngle(data, 45.67f);
    canProcessIncomingFrame(CAN_ID_ANGLE_CMD, data);
    EXPECT_NEAR(gCanSystem.desiredAngle, 45.67f, 0.001, "T4 +45.67 deg");

    packAngle(data, -90.0f);
    canProcessIncomingFrame(CAN_ID_ANGLE_CMD, data);
    EXPECT_NEAR(gCanSystem.desiredAngle, -90.0f, 0.001, "T5 -90 deg");

    /* T6 large positive */
    packAngle(data, 1234.56f);
    canProcessIncomingFrame(CAN_ID_ANGLE_CMD, data);
    EXPECT_NEAR(gCanSystem.desiredAngle, 1234.56f, 0.01, "T6 +1234.56 deg");

    /* T7 large negative */
    packAngle(data, -1234.56f);
    canProcessIncomingFrame(CAN_ID_ANGLE_CMD, data);
    EXPECT_NEAR(gCanSystem.desiredAngle, -1234.56f, 0.01, "T7 -1234.56 deg");

    /* T8 angle sweep -1000..+1000 deg, step 1 deg, round-trip */
    for (int d = -1000; d <= 1000; ++d) {
        float deg = (float)d;
        packAngle(data, deg);
        canProcessIncomingFrame(CAN_ID_ANGLE_CMD, data);
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "T8 sweep %+d deg", d);
        EXPECT_NEAR(gCanSystem.desiredAngle, deg, 0.005, lbl);
    }

    /* T9 zero angle (4 zero bytes) */
    data[0] = 0; data[1] = 0; data[2] = 0; data[3] = 0;
    canProcessIncomingFrame(CAN_ID_ANGLE_CMD, data);
    EXPECT_NEAR(gCanSystem.desiredAngle, 0.0f, 0.001, "T9 zero angle");

    /* T10 endianness probe: bytes 0x78 0x56 0x34 0x12
     * → int32 0x12345678 = 305419896 → /100 = 3054198.96 deg */
    data[0] = 0x78; data[1] = 0x56; data[2] = 0x34; data[3] = 0x12;
    canProcessIncomingFrame(CAN_ID_ANGLE_CMD, data);
    EXPECT_NEAR(gCanSystem.desiredAngle, 3054198.96f, 1.0, "T10 LE byte order");

    /* T11 unknown CAN ID must not change anything */
    gCanSystem.motorStart   = 7;
    gCanSystem.desiredAngle = 12.34f;
    data[0] = 99; data[1] = 99; data[2] = 99; data[3] = 99;
    canProcessIncomingFrame(0x999, data);
    EXPECT_EQ_INT(gCanSystem.motorStart, 7,        "T11 unknown ID preserves motor");
    EXPECT_NEAR(gCanSystem.desiredAngle, 12.34f, 0.001, "T11 unknown ID preserves angle");

    if (failures == 0) {
        std::fprintf(stderr, "all can_protocol tests PASS\n");
    } else {
        std::fprintf(stderr, "%d failure(s) in test_can_protocol\n", failures);
    }
    return failures;
}
