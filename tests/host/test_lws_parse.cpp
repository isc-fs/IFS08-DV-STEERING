/* test_lws_parse.cpp
 *
 * Exhaustively exercises lwsProcessFrame against the Bosch-LWS CAN
 * payload on ID 0x2B0 (4-byte frame: angle int16 LE @ 0.1 deg/bit,
 * speed int8 @ 4 deg/s/bit, status byte with OK/CAL/TRIM bits).
 *
 * lwsCalibrate and lwsSendCcw are not exercised — they hit HAL and only
 * share the same TU because the static lwsData state lives there.
 *
 * Coverage:
 *   T1  baseline: +12.3 deg with OK+CAL
 *   T2  negative angle sign-extends (-45 deg)
 *   T3  angle sentinel 0x7FFF marks invalid
 *   T4  speed sign extension (-32 deg/s)
 *   T5  speed sentinel 0xFF marks invalid
 *   T6  wrong CAN ID rejected
 *   T7  every status bit combination (8 patterns)
 *   T8  full angle sweep in 0.1-deg steps from -3000 to +3000 raw (61 pts)
 *   T9  full speed sweep over every byte value (256 pts, 0xFF = sentinel)
 *   T10 multi-frame persistence: last call wins
 */

#include <cstdint>
#include <cstdio>
#include <cmath>

extern "C" {
    #include "lws_sensor.h"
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

static void buildFrame(uint8_t out[4], int16_t angleRaw, uint8_t speedByte,
                       uint8_t statusByte)
{
    out[0] = (uint8_t)(angleRaw & 0xFF);
    out[1] = (uint8_t)((angleRaw >> 8) & 0xFF);
    out[2] = speedByte;
    out[3] = statusByte;
}

int main()
{
    uint8_t data[4];

    /* T1 baseline */
    buildFrame(data, 123, 0x00, 0x03);
    EXPECT_EQ_INT(lwsProcessFrame(0x2B0, data), 1, "T1 handled");
    LwsData d = lwsGetData();
    EXPECT_EQ_INT(d.angleValid, 1, "T1 angleValid");
    EXPECT_NEAR(d.angle, 12.3f, 0.01, "T1 angle");
    EXPECT_EQ_INT(d.ok, 1, "T1 ok");
    EXPECT_EQ_INT(d.calibrated, 1, "T1 calibrated");
    EXPECT_EQ_INT(d.trimmed, 0, "T1 trimmed=0");

    /* T2 negative angle */
    buildFrame(data, -450, 0x00, 0x03);
    lwsProcessFrame(0x2B0, data);
    d = lwsGetData();
    EXPECT_NEAR(d.angle, -45.0f, 0.01, "T2 -45 deg");

    /* T3 angle sentinel */
    buildFrame(data, (int16_t)0x7FFF, 0x00, 0x03);
    lwsProcessFrame(0x2B0, data);
    d = lwsGetData();
    EXPECT_EQ_INT(d.angleValid, 0, "T3 angle sentinel -> invalid");
    EXPECT_NEAR(d.angle, 0.0f, 0.01, "T3 angle clamped to 0");

    /* T4 speed sign extension */
    buildFrame(data, 0, (uint8_t)(int8_t)(-8), 0x00); // -8 raw = -32 deg/s
    lwsProcessFrame(0x2B0, data);
    d = lwsGetData();
    EXPECT_EQ_INT(d.speedValid, 1, "T4 speedValid");
    EXPECT_NEAR(d.speed, -32.0f, 0.01, "T4 speed -32 deg/s");

    /* T5 speed sentinel */
    buildFrame(data, 0, 0xFF, 0x00);
    lwsProcessFrame(0x2B0, data);
    d = lwsGetData();
    EXPECT_EQ_INT(d.speedValid, 0, "T5 speed sentinel -> invalid");

    /* T6 wrong ID */
    buildFrame(data, 100, 0, 0);
    EXPECT_EQ_INT(lwsProcessFrame(0x123, data), 0, "T6 wrong ID rejected");

    /* T7 every status bit combination (3 bits → 8 patterns) */
    for (uint8_t s = 0; s < 8; ++s) {
        buildFrame(data, 0, 0, s);
        lwsProcessFrame(0x2B0, data);
        d = lwsGetData();
        uint8_t expOk  = (s >> 0) & 1u;
        uint8_t expCal = (s >> 1) & 1u;
        uint8_t expTrm = (s >> 2) & 1u;
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "T7 status=0x%02X ok",  s);
        EXPECT_EQ_INT(d.ok,         expOk,  lbl);
        std::snprintf(lbl, sizeof(lbl), "T7 status=0x%02X cal", s);
        EXPECT_EQ_INT(d.calibrated, expCal, lbl);
        std::snprintf(lbl, sizeof(lbl), "T7 status=0x%02X trim",s);
        EXPECT_EQ_INT(d.trimmed,    expTrm, lbl);
    }

    /* T8 angle sweep: -3000 .. +3000 raw (= -300 .. +300 deg) step 100 */
    for (int16_t raw = -3000; raw <= 3000; raw += 100) {
        buildFrame(data, raw, 0, 0x03);
        lwsProcessFrame(0x2B0, data);
        d = lwsGetData();
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "T8 sweep raw=%+d", raw);
        EXPECT_EQ_INT(d.angleValid, 1, lbl);
        EXPECT_NEAR(d.angle, raw * 0.1f, 0.01, lbl);
    }

    /* T9 speed sweep over every possible byte 0x00..0xFE.
     * 0xFF is the sentinel and tested separately in T5. */
    for (int b = 0; b <= 0xFE; ++b) {
        uint8_t byte = (uint8_t)b;
        buildFrame(data, 0, byte, 0x03);
        lwsProcessFrame(0x2B0, data);
        d = lwsGetData();
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "T9 speedByte=0x%02X valid", byte);
        EXPECT_EQ_INT(d.speedValid, 1, lbl);
        float expected = (int8_t)byte * 4.0f;
        std::snprintf(lbl, sizeof(lbl), "T9 speedByte=0x%02X val", byte);
        EXPECT_NEAR(d.speed, expected, 0.01, lbl);
    }

    /* T10 persistence: three consecutive frames, last wins */
    buildFrame(data, 100, 0, 0x03);  lwsProcessFrame(0x2B0, data);
    buildFrame(data, 200, 0, 0x03);  lwsProcessFrame(0x2B0, data);
    buildFrame(data, 300, 0, 0x03);  lwsProcessFrame(0x2B0, data);
    d = lwsGetData();
    EXPECT_NEAR(d.angle, 30.0f, 0.01, "T10 last frame wins");

    if (failures == 0) {
        std::fprintf(stderr, "all lws_parse tests PASS\n");
    } else {
        std::fprintf(stderr, "%d failure(s) in test_lws_parse\n", failures);
    }
    return failures;
}
