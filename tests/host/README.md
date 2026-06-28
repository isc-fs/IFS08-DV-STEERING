# STEERING host-build unit tests

Pure-logic unit tests that run on x86 (no STM32 hardware needed).
Build and run from this directory:

```
make           # build all tests
make run       # build + run, prints PASS/FAIL per assertion, exits 0 on green
make clean
```

Requires only `g++` (or `clang++`). No CubeMX, no ARM toolchain.

## What is tested

| Test | File | Covers |
|---|---|---|
| `test_lws_parse` | `test_lws_parse.cpp` | `lwsProcessFrame` parsing of the 0x2B0 frame — angle little-endian decode, sentinel 0x7FFF, sign extension, speed scaling, sentinel 0xFF, status bits, rejection of non-LWS IDs. |
| `test_can_protocol` | `test_can_protocol.cpp` | `canProcessIncomingFrame` for both message IDs — motor start/stop (0x10), desired angle (0x20) with int32-LE×0.01 scaling, negative angles, large angles, rejection of unknown IDs. |
| `test_steering_math` | `test_steering_math.cpp` | Spec test for `degreesToSteps` / `stepsToDegrees` — zero, ±90°, ±360°, round-trip tolerance, behaviour with a homing offset. See "Caveats" below. |

## What is NOT tested

- Anything that calls HAL functions (`lwsCalibrate`, all `canSend*`, `stepperInit`, `moveToPosition`, `checkMaxAngle`, etc.). Hardware-bound; covered by bench validation, not host tests.
- `canBus*` and `cdcLogger*` — thin HAL/USB wrappers.
- The main-loop state machine in `main.c` — same reason; only the helpers it relies on are tested.

## Caveats

`test_steering_math` is a **spec test**, not a regression test. The
helpers `degreesToSteps` / `stepsToDegrees` live in `Core/Src/main.c`
which cannot be linked from a host build (it contains `int main(void)`
and HAL init). The test file re-declares the formula verbatim and
asserts the math. If `main.c` diverges from the formula in this test,
**the test will still pass.** Follow-up to make it a true regression
test: move the two `static inline` helpers into a small
`Core/Inc/steering_math.h`, then `#include` it from both `main.c` and
this test.

The stubs in `stubs/` only declare what the tested .c files
reference symbolically (HAL types, FDCAN constants, `HAL_Delay`,
`HAL_FDCAN_AddMessageToTxFifoQ` returning `HAL_OK`). The TX helpers
(`canSendMotorStart`, `canSendDesiredAngle`, `canSendDrivingDynamics1`,
`lwsSendCcw`) link successfully but their behaviour is never asserted.
