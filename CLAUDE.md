# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

Embedded firmware for the **Driverless Steering** system of the IFS08 Formula Student car. Runs on an **STM32H733XG** (Cortex-M7, 480 MHz) using STM32 HAL. The MCU drives a stepper motor that steers the car based on angle commands received over CAN.

## Build

Requires `arm-none-eabi-gcc` and `ninja` on `PATH`.

```bash
# Configure (first time or after CMakeLists changes)
cmake --preset Debug

# Build
cmake --build build/Debug

# Release build
cmake --preset Release && cmake --build build/Release
```

The output is `build/Debug/DIRECION.elf`. Flash with STM32CubeProgrammer or an ST-Link probe. `compile_commands.json` is generated at `build/Debug/` and picked up automatically by clangd (see `.clangd`).

Motion correctness (does the stepper actually reach the commanded angle, does homing converge) can only be validated on the bench with the real hardware. The pure-logic pieces (CAN packing/parsing, LWS frame parsing, angle-limit and divergence safety checks, the acceleration algorithm) have a native host test suite — see [Testing](#testing).

### Regenerating from CubeMX (`DIRECION.ioc`)

Regeneration should leave `Core/Src/main.c` and `Core/Inc/main.h` with a **clean `git diff`**. If it doesn't, something below has been undone — check rather than accept the diff.

Nothing that matters may live between the generated assignments: CubeMX deletes it every time. Anything worth keeping goes in a `USER CODE` block or in the `.ioc`. Two cases already bit us and are now pinned down:

- **`FDCAN2/FDCAN3.MessageRAMOffset` (387 / 646) are set in the `.ioc`**, both as a key and in that instance's `IPParameters` list — CubeMX only emits parameters named in `IPParameters`. They were previously hand-edits in generated code and got silently reset to `0` on every regeneration. That matters: the three FDCAN instances share one Message RAM, so `0` overlaps FDCAN2/FDCAN3's sections onto FDCAN1's — the LWS + uDV bus — and corrupts the Tx/Rx buffers. **Do not "clean up" these `.ioc` keys.**
- The rationale for `AutoRetransmission = DISABLE` lives in `USER CODE BEGIN FDCAN1_Init 1`, and the `BTN` pull-up rationale in `USER CODE BEGIN MX_GPIO_Init_2`, for the same reason.

Note `USER CODE BEGIN FDCAN<n>_Init 1` sits *before* the generated assignments (so code there is overwritten — comments only), and `..._Init 2` sits *after* `HAL_FDCAN_Init()` (too late to change `Init` fields).

Regeneration does rewrite `.mxproject`, `Drivers/` and `Middlewares/` with `\` path separators and CRLF line endings — pure churn, revert it (`git checkout -- .mxproject Drivers/ Middlewares/`).

## Testing

`tests/` is a **separate, host-native** CMake project (not part of the ARM firmware build) that compiles the actual production `.c` files against a minimal fake HAL (`tests/fakes/`) instead of the real STM32 HAL, so the safety-critical logic can run and be asserted on without hardware.

```bash
cmake -S tests -B tests/build
cmake --build tests/build
ctest --test-dir tests/build --output-on-failure
```

Covered: `comunicacion_direccion.c` (CAN packing/parsing), `lws_sensor.c` (LWS frame parsing), `stepper.c` (the Austin acceleration algorithm, driven by manually invoking `HAL_TIM_PeriodElapsedCallback`), `direccion_control.c` (angle-limit and motor/LWS-divergence safety checks), and `calibracion.c` (the full end-stop calibration state machine against a RAM storage fake). Not covered: `main.c`'s peripheral init boilerplate, USB CDC, `cal_storage_flash.c`, and anything that needs real timing or the physical motor.

Because several of these modules keep state in file-scope statics with no reset hook (`stepper.c`'s motion state, `direccion_control.c`'s divergence debounce timer), their test files run scenarios as one continuous narrative per process rather than independent isolated cases — see the comments at the top of `tests/test_stepper.c` and `tests/test_direccion_control.c` before adding new cases.

## Architecture

The firmware is single-threaded (bare-metal, no RTOS). The main loop runs continuously; the only interrupt is TIM3's period-elapsed callback, which drives the stepper ISR.

### Module map

| Module | Files | Responsibility |
|---|---|---|
| **stepper** | `Core/Src/stepper.c`, `Core/Inc/stepper.h` | Acceleration/deceleration algorithm (Austin/AccelStepper, Eq. 13/16). TIM3 PWM generates STEP pulses; DIR pin controls direction. All motion state is volatile and updated inside `HAL_TIM_PeriodElapsedCallback`. |
| **lws_sensor** | `Core/Src/lws_sensor.c`, `Core/Inc/lws_sensor.h` | Steering-wheel angle sensor (Bosch LWS F02U.V02.894-01, ±780°, 100 Hz). Parses `0x2B0` (angle int16 LE ×0.1°, 7FFFh sentinel; speed **unsigned** 0–1016°/s ×4; status bits OK/CAL/TRIM). Calibration per datasheet on `0x7C0`: CCW=5h (erase) then CCW=3h (set zero, wheel straight), each **confirmed against the CAL bit** — `LWS_Calibrate` returns error if the sensor doesn't report CAL=1 with angle ≈0. Zero the sensor after every assembly. `LWS_Sano()` gates on OK + validity + CAL + freshness. |
| **comunicacion_direccion** | `Core/Src/comunicacion_direccion.c`, `Core/Inc/comunicacion_direccion.h` | CAN protocol for the steering system. Receives motor-start (`0x520`, 1 byte) and desired-angle (`0x521`, `int32 × 100` LE) commands into global `G_SistemaCAN`. Sends `CAN_Send_DrivingDynamics1` (`0x528`) at 100 Hz on FDCAN1 with LWS angle, target angle, and motor angle each packed as `int8 × 2` (0.5°/bit), a signed motor-status byte (`ESTADO_MOTOR_OFF`/`_ON`/`_EMERGENCIA`), and a power-on zero-cal OK flag in byte 6 (`CAN_Set_CalArranqueOk`, 1 = boot LWS re-zero confirmed — consumed by the uDV). |
| **can_bus** | `Core/Src/can_bus.c`, `Core/Inc/can_bus.h` | FDCAN1 init helper — sets up pass-all filter, starts the peripheral, enables RX FIFO0 interrupt. |
| **cdc_print** | `Core/Src/cdc_print.c`, `Core/Inc/cdc_print.h` | Routes `printf` over USB CDC (HS). Implements a circular queue (`CDC_QUEUE_SIZE` bytes) and a `_write` syscall override. Must call `CDC_Logger_Flush()` each loop iteration to drain the queue. |
| **direccion_control** | `Core/Src/direccion_control.c`, `Core/Inc/direccion_control.h` | Angle-limit and safety logic, extracted out of `main.c` so it's unit-testable without the CubeMX peripheral-init boilerplate: `Ir_a_Grados` (saturates + applies calibration `offset` + commands the stepper), `ckear_angulo_max`/`angulo_supera_recentrado` (LWS-based limit checks), `Angulo_Motor_Centrado`, and `motor_lws_diverge` (debounced motor-vs-LWS divergence detector). The three angle limits are **runtime variables** (`angulo_limite_*`), initialised to the `ANGULO_LIMITE_*` defaults and overwritten by the end-stop calibration. Also owns `Driver_Power(bool)` — the **only** place allowed to touch `RELE_DRIVER_Pin`, translating "motor powered / cut" into a pin level via `RELE_CORTA_AL_ENERGIZAR`. |
| **calibracion** | `Core/Src/calibracion.c`, `Core/Inc/calibracion.h` | End-stop calibration mode (car lifted). Manual by design: motor de-energised while the operator holds the wheel at each lock (~2 s, captured via stable LWS reading), then plausibility validation, flash persistence, and a motorised low-speed verification sweep to ±limit that never touches the stops (divergence-supervised). Non-blocking state machine ticked from the main loop; entered via CAN `0x522`=1 (only from `DIR_INACTIVO`), abortable with `0x522`=2, progress broadcast on `0x529`. Derives `angulo_limite_*` from the measured usable half-range (`min(|pos|, |neg|)` minus `CAL_MARGEN_*`). |
| **cal_storage** | `Core/Inc/cal_storage.h`, `Core/Src/cal_storage_flash.c` | Persistence of the 32-byte calibration record (magic + extremes + checksum = one H733 flash word) in flash sector 7 (`0x080E0000`, reserved in the linker script — FLASH region is 896K). Append-style writes avoid the sector erase (which stalls the single-bank CPU ~1-2 s against a ~2 s IWDG) except after ~4096 saves. Host tests replace it with a RAM fake. |
| **bench_stubs** | `Core/Inc/bench_stubs.h` | Bench-only compile-time switches (same convention as IFS08-DV-uDV). `BENCH_STUB_EMERGENCIA=1` suppresses every absolute-cutoff trip with a 1 Hz CDC warning instead of halting; **must be 0 for track operation**. |

### Board pin map (PCB_DV_DIR + MAIN_LITE)

The MCU is **not** on the steering board. It sits on the MAIN_LITE module, which exposes PB4–PB9 as generic `GPIO1..GPIO6` on its `J3` header; the steering board's `MCU1` symbol mates with it (`MCU1` 1–18 ↔ MAIN_LITE `J3` 1–18, `MCU1` 19–36 ↔ `J4` 1–18) and gives each line its real function. **The steering-board net names are not the firmware names** — several are stale labels inherited from the MAIN_LITE-derived template. Verify against the netlist, not the label.

| MCU | Firmware name | Steering-board net | Physically |
|---|---|---|---|
| PB4 | `STEP` (TIM3_CH1) | `RTDS` *(stale label)* | J7 pin 1 → stepper driver |
| PB5 | `DIR` | `START_FIL` *(stale label)* | J7 pin 2 → stepper driver |
| PB6 | `RELE_DRIVER` | `Gate_input` | Q1 gate → K1 relay coil → switches motor power (J2 → J3). **Rest state = motor powered** (measured); driving PB6 high energises the coil and cuts. |
| PB7 | `LED_STATUS` | `led_status` | LED U5 (only MCU-driven LED on the board) |
| PB8 | `BTN` | `btn_control` | SW1 tactile switch to GND — **input, active low**; currently unused by the firmware |
| PB9 | `NC_PB9` | `GPIO6` | **Not connected** — dangling on the steering board; do not use |

Other lines: FDCAN1 (PD0/PD1) is the only CAN bus routed to the board (J4/J6, via MAIN_LITE transceiver U2). FDCAN2/FDCAN3 are still initialised but reach no connector here. J7 pins 4–6 are spare.

### Main control flow (`Core/Src/main.c`)

1. **Startup**: initialise HAL, clocks, peripherals, USB CDC, all three FDCAN buses, then re-zero the LWS on every boot (`LWS_Calibrate`, unconditional — there is no button gate). The wheel must be physically straight at power-on.
2. **`Arranque()`**: homing routine — powers the motor (`Driver_Power(true)`), moves to the angle that cancels the current LWS reading, waits up to 4 s (4000 × 1 ms polling) for the stepper to reach centre. Sets the software `offset` so that "0 degrees" maps to the physical centre. On failure it calls `Apagar_Y_Parpadear_Para_Siempre()`.
3. **`Apagar_Y_Parpadear_Para_Siempre()`**: the single absolute-cutoff path — cuts motor power (`Driver_Power(false)`), then loops forever toggling the status LED and broadcasting `0x528` with `ESTADO_MOTOR_EMERGENCIA` every 100 ms. Never returns; requires a physical reset. All fault paths (emergency angle, motor/LWS divergence, failed homing, exhausted recentering) funnel through this instead of duplicating the blink loop. **The cut exists only while this loop keeps running**: the relay's rest state is motor-powered, so it is the firmware actively holding PB6 high that cuts. This is why the loop refreshes the IWDG on purpose — letting the watchdog fire would reset the MCU, drop the relay, and re-power the motor it just cut. Don't "tidy away" that refresh.
4. **Main loop**:
   - Flush CDC log buffer.
   - Consume any pending `0x522` calibration command (start only accepted from `DIR_INACTIVO` with `motor_start` off). While calibration mode is active, `Cal_Tick()` owns the driver/motion and the normal supervision below does not run (the wheel must be able to exceed the limits while hunting the stops); `0x528` reports `ESTADO_MOTOR_CALIBRANDO` and `0x529` broadcasts phase/error/results at 20 Hz.
   - Emergency check (`ckear_angulo_max`): if `|angle| > ANGULO_LIMITE_EMERGENCIA`, call `Apagar_Y_Parpadear_Para_Siempre()`.
   - Divergence check (`motor_lws_diverge`): compares the motor's believed angle (`Angulo_Motor_Centrado()`, stepper position minus `offset`) against the independent LWS reading. If they differ by more than `DIVERGENCIA_ANGULO_MAX` for longer than `DIVERGENCIA_TIEMPO_MS`, treats it as sustained step loss and calls `Apagar_Y_Parpadear_Para_Siempre()`.
   - Recentre check (`angulo_supera_recentrado`): if `|angle| > ANGULO_LIMITE_RECENTRADO`, calls `Recentrar_Y_Apagar()`, which tries to drive back to 0° before ultimately calling `Apagar_Y_Parpadear_Para_Siempre()`.
   - The sinusoidal test-trajectory helper (`Actualizar_Seno_Trayectoria`) still exists but is currently **not called** from the loop — test mode is disabled; the old timing variables are kept only to silence unused-variable warnings.
   - **Operational mode**: when `G_SistemaCAN.motor_start` is set, call `Arranque()` once then track `G_SistemaCAN.angulo_deseado` each loop iteration via `Ir_a_Grados()`; otherwise motor power is held cut.
   - `LED_STATUS` (PB7) mirrors `Stepper_Moviendose()` as a motion indicator. It is the only MCU-driven LED on the board, so it is shared with the boot re-zero result blink and the emergency blink (neither overlaps the loop).
   - Every 10 ms (100 Hz), broadcasts `CAN_Send_DrivingDynamics1` (`0x528`) on FDCAN1 with the current LWS angle, desired angle, actual motor angle (`Angulo_Motor_Centrado()`), and motor status (`ESTADO_MOTOR_ON`/`_OFF` based on `motor_start`); `0x529` CalStatus stays on its own 50 ms (20 Hz) cadence.
5. **`HAL_FDCAN_RxFifo0Callback`** (ISR): dispatches every incoming frame to both `LWS_ProcessFrame` and `CAN_Process_IncomingFrame`. All three FDCAN instances share the same callback.

### Key constants (tune these for the physical hardware)

| Constant | Location | Meaning |
|---|---|---|
| `STEPPER_MAX_SPEED` | `stepper.h` | Max step rate (steps/s). Increase until motor loses steps, then back off 20%. |
| `STEPPER_ACCELERATION` | `stepper.h` | Step rate² ramp. Decrease if motor vibrates on ramps. |
| `REDUCTORA` | `direccion_control.h` | Gearbox + sprocket ratio. Multiply by drive-chain reduction when gear ratio changes. |
| `STEPS_POR_REVOLUCION` | `direccion_control.h` | Microstepping × 200 full steps/rev. Must match stepper driver DIP switches. |
| `ANGULO_LIMITE_MOTOR` | `direccion_control.h` | Soft limit for commanded angle (60°). **Default only** — the runtime value `angulo_limite_motor` is overwritten by the end-stop calibration. |
| `ANGULO_LIMITE_EMERGENCIA` | `direccion_control.h` | Hard limit; motor is cut and firmware halts if exceeded (70°). Default only, see above. |
| `CAL_SEMIRRANGO_MIN/MAX`, `CAL_CENTRO_MAX` | `calibracion.h` | Plausibility band for a captured end-stop calibration; set to the real steering geometry once known. |
| `CAL_MARGEN_MOTOR/RECENTRADO/EMERGENCIA` | `calibracion.h` | Margins subtracted from the measured usable half-range to derive the three runtime limits. |
| `RELE_CORTA_AL_ENERGIZAR` | `direccion_control.h` | Polarity of the K1 motor-power relay. `1` = energising the coil **cuts** power. **Measured, not inferred**: with the board unpowered there is continuity J2+ ↔ J3+, so `Relay_Out` sits on the NC contacts (12/22; the NO pair 14/24 is unconnected). Re-measure after any board change — a wrong value leaves the motor live while the firmware believes it cut power, including on the absolute-cutoff path. |
| `DIVERGENCIA_ANGULO_MAX` | `direccion_control.h` | Max tolerated gap (°) between motor-believed angle and LWS reading before suspecting step loss (8°); tune on the bench. |
| `DIVERGENCIA_TIEMPO_MS` | `direccion_control.h` | How long the divergence must persist before it's treated as a fault (1500 ms) — covers the accel/decel ramp. |

## Branch & PR workflow

All work goes through feature branches off `dev`. Never commit directly to `dev` or `main`.

```
feat/<n>-<short-title>   # new functionality
fix/<n>-<short-title>    # bug fix
```

The next number for each type = last **closed** GitHub issue of that label + 1.  
Pushing a new branch opens a tracking issue automatically (GitHub Actions). PRs must target `dev` and include `Closes #<issue-number>` in the description. `main` receives merges from `dev` only after bench/HIL validation.
