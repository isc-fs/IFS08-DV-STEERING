/* test_steering_math.cpp
 *
 * Spec test for the degrees <-> steps conversion in main.c
 * (degreesToSteps / stepsToDegrees). main.c can't be linked from
 * a host build (carries int main() + HAL state machine), so this
 * file re-declares the formula verbatim and asserts the math.
 * To turn this into a true regression test, move the two static
 * inlines to a header (steering_math.h) and #include it from both
 * main.c and this file.
 *
 * Coverage:
 *   T1  zero baseline (offset 0)
 *   T2  +/-90, +/-180, +/-360 with offset 0
 *   T3  full revolution maps to STEPS_PER_REVOLUTION steps
 *   T4  named-value round-trips with offset 0
 *   T5  every-degree sweep -360..+360, offset 0
 *   T6  every-degree sweep with several offsets (-180, -45, 0, 30, 90, 180)
 *   T7  closure: degreesToSteps(stepsToDegrees(n)) ~= n for many n
 *   T8  monotonicity: degrees increases => steps increases
 *   T9  sign symmetry: degreesToSteps(+d, 0) == -degreesToSteps(-d, 0)
 *   T10 very small angles (0.1 .. 1 deg)
 */

#include <cstdint>
#include <cstdio>
#include <cmath>
#include <initializer_list>

#define STEPS_PER_REVOLUTION 1600
#define GEAR_RATIO           1

/* Verbatim copy of the helpers in Core/Src/main.c. */
static int32_t degreesToSteps(float degrees, int32_t offset)
{
    return (int32_t)((degrees + (float)offset)
                     * ((float)(STEPS_PER_REVOLUTION * GEAR_RATIO) / 360.0f));
}

static float stepsToDegrees(int32_t steps, int32_t offset)
{
    return ((float)steps * 360.0f
            / (float)(STEPS_PER_REVOLUTION * GEAR_RATIO))
           - (float)offset;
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

int main()
{
    /* T1 zero baseline */
    EXPECT_EQ_INT(degreesToSteps(0.0f, 0), 0, "T1 0 deg -> 0 steps");
    EXPECT_NEAR(stepsToDegrees(0, 0),      0.0f, 0.001, "T1 0 steps -> 0 deg");

    /* T2 named values */
    EXPECT_EQ_INT(degreesToSteps(  90.0f, 0),   400, "T2 +90 deg");
    EXPECT_EQ_INT(degreesToSteps( -90.0f, 0),  -400, "T2 -90 deg");
    EXPECT_EQ_INT(degreesToSteps( 180.0f, 0),   800, "T2 +180 deg");
    EXPECT_EQ_INT(degreesToSteps(-180.0f, 0),  -800, "T2 -180 deg");
    EXPECT_EQ_INT(degreesToSteps( 360.0f, 0),  1600, "T2 +360 deg");
    EXPECT_EQ_INT(degreesToSteps(-360.0f, 0), -1600, "T2 -360 deg");
    EXPECT_NEAR(stepsToDegrees( 400, 0),   90.0f, 0.001, "T2 +400 steps");
    EXPECT_NEAR(stepsToDegrees(-400, 0),  -90.0f, 0.001, "T2 -400 steps");

    /* T3 one full revolution */
    EXPECT_EQ_INT(degreesToSteps(360.0f, 0), STEPS_PER_REVOLUTION,
                  "T3 360 deg -> STEPS_PER_REVOLUTION");

    /* T4 named-value round-trips with offset 0.
     * Worst-case truncation: 360/1600 = 0.225 deg per cast. */
    for (float deg : {-180.0f, -90.0f, -45.0f, -1.0f, 0.0f, 1.0f, 12.3f, 90.0f, 180.0f}) {
        float back = stepsToDegrees(degreesToSteps(deg, 0), 0);
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "T4 round-trip %+.2f deg", (double)deg);
        EXPECT_NEAR(back, deg, 0.25, lbl);
    }

    /* T5 every-degree sweep -360..+360 with offset 0 */
    for (int d = -360; d <= 360; ++d) {
        float deg  = (float)d;
        float back = stepsToDegrees(degreesToSteps(deg, 0), 0);
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "T5 sweep %+d deg", d);
        EXPECT_NEAR(back, deg, 0.25, lbl);
    }

    /* T6 every-degree sweep with several offsets */
    for (int32_t off : {-180, -45, 0, 30, 90, 180}) {
        for (int d = -180; d <= 180; ++d) {
            float deg  = (float)d;
            float back = stepsToDegrees(degreesToSteps(deg, off), off);
            char lbl[80];
            std::snprintf(lbl, sizeof(lbl),
                          "T6 sweep deg=%+d off=%+d", d, (int)off);
            EXPECT_NEAR(back, deg, 0.25, lbl);
        }
    }

    /* T7 closure on steps */
    for (int32_t off : {-90, 0, 30, 90}) {
        for (int32_t n : {-1600, -800, -400, -100, -1, 0, 1, 100, 400, 800, 1600}) {
            int32_t recovered = degreesToSteps(stepsToDegrees(n, off), off);
            long long diff    = (long long)recovered - (long long)n;
            char lbl[80];
            std::snprintf(lbl, sizeof(lbl),
                          "T7 closure n=%d off=%+d", (int)n, (int)off);
            if (diff < -1 || diff > 1) {
                std::fprintf(stderr, "FAIL %s: got %d, diff=%lld\n",
                             lbl, (int)recovered, diff);
                ++failures;
            }
        }
    }

    /* T8 monotonicity: as degrees increases, steps increases */
    int32_t prev = degreesToSteps(-360.0f, 0);
    for (int d = -359; d <= 360; ++d) {
        int32_t curr = degreesToSteps((float)d, 0);
        if (curr < prev) {
            std::fprintf(stderr,
                         "FAIL T8 monotonicity broken at d=%d: prev=%d curr=%d\n",
                         d, (int)prev, (int)curr);
            ++failures;
        }
        prev = curr;
    }

    /* T9 sign symmetry: degreesToSteps(+d, 0) == -degreesToSteps(-d, 0)
     * (allowing 1 step of asymmetry from integer truncation toward zero) */
    for (int d = 1; d <= 360; ++d) {
        int32_t pos = degreesToSteps( (float)d, 0);
        int32_t neg = degreesToSteps(-(float)d, 0);
        long long sum = (long long)pos + (long long)neg;
        if (sum < -1 || sum > 1) {
            std::fprintf(stderr,
                         "FAIL T9 sign symmetry at d=%d: +d=%d -d=%d sum=%lld\n",
                         d, (int)pos, (int)neg, sum);
            ++failures;
        }
    }

    /* T10 very small angles */
    EXPECT_EQ_INT(degreesToSteps(0.1f, 0),  0, "T10 +0.1 deg -> 0 steps (truncation)");
    EXPECT_EQ_INT(degreesToSteps(0.3f, 0),  1, "T10 +0.3 deg -> 1 step");
    EXPECT_EQ_INT(degreesToSteps(1.0f, 0),  4, "T10 +1 deg   -> 4 steps");
    EXPECT_EQ_INT(degreesToSteps(-1.0f, 0), -4, "T10 -1 deg  -> -4 steps");

    if (failures == 0) {
        std::fprintf(stderr, "all steering_math tests PASS\n");
    } else {
        std::fprintf(stderr, "%d failure(s) in test_steering_math\n", failures);
    }
    return failures;
}
