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

There are no unit tests — validation is done on the bench with the actual hardware.

## Architecture

The firmware is single-threaded (bare-metal, no RTOS). The main loop runs continuously; the only interrupt is TIM3's period-elapsed callback, which drives the stepper ISR.

### Module map

| Module | Files | Responsibility |
|---|---|---|
| **stepper** | `Core/Src/stepper.c`, `Core/Inc/stepper.h` | Acceleration/deceleration algorithm (Austin/AccelStepper, Eq. 13/16). TIM3 PWM generates STEP pulses; DIR pin controls direction. All motion state is volatile and updated inside `HAL_TIM_PeriodElapsedCallback`. |
| **lws_sensor** | `Core/Src/lws_sensor.c`, `Core/Inc/lws_sensor.h` | Steering-wheel angle sensor (LWS). Parses frames from CAN ID `0x2B0`; calibration writes to `0x7C0`. Exposes `LWS_Data_t` (angle in °, speed in °/s, validity flags). |
| **comunicacion_direccion** | `Core/Src/comunicacion_direccion.c`, `Core/Inc/comunicacion_direccion.h` | CAN protocol for the steering system. Receives motor-start (`0x10`, 1 byte) and desired-angle (`0x20`, `int32 × 100` LE) commands into global `G_SistemaCAN`. Sends `CAN_Send_DrivingDynamics1` (`0x500`) at 20 Hz on FDCAN1 with LWS angle, target angle, and motor angle each packed as `int8 × 2` (0.5°/bit). |
| **can_bus** | `Core/Src/can_bus.c`, `Core/Inc/can_bus.h` | FDCAN1 init helper — sets up pass-all filter, starts the peripheral, enables RX FIFO0 interrupt. |
| **cdc_print** | `Core/Src/cdc_print.c`, `Core/Inc/cdc_print.h` | Routes `printf` over USB CDC (HS). Implements a circular queue (`CDC_QUEUE_SIZE` bytes) and a `_write` syscall override. Must call `CDC_Logger_Flush()` each loop iteration to drain the queue. |

### Main control flow (`Core/Src/main.c`)

1. **Startup**: initialise HAL, clocks, peripherals, USB CDC, all three FDCAN buses, then optionally calibrate the LWS if the D3 button is held on boot.
2. **`Arranque()`**: homing routine — enables motor driver (D6 pin), moves to the angle that cancels the current LWS reading, waits up to 4 s (4000 × 1 ms polling) for the stepper to reach centre. Sets the software `offset` so that "0 degrees" maps to the physical centre. On failure or on an exceeded emergency angle, it disables the motor and blinks D5 forever.
3. **Main loop**:
   - Flush CDC log buffer.
   - Emergency check (`ckear_angulo_max`): if `|angle| > ANGULO_LIMITE_EMERGENCIA`, disable motor and blink D5 forever (halts the loop).
   - The sinusoidal test-trajectory helper (`Actualizar_Seno_Trayectoria`) still exists but is currently **not called** from the loop — test mode is disabled (D3 is treated as always active); the old timing variables are kept only to silence unused-variable warnings.
   - **Operational mode**: when `G_SistemaCAN.motor_start` is set, call `Arranque()` once then track `G_SistemaCAN.angulo_deseado` each loop iteration via `Ir_a_Grados()`; otherwise the motor driver is held disabled.
   - D4 pin mirrors `Stepper_Moviendose()` as a motion indicator.
   - Every 50 ms (20 Hz), broadcasts `CAN_Send_DrivingDynamics1` (`0x500`) on FDCAN1 with the current LWS angle, desired angle, and actual motor angle (derived from `Stepper_Posicion()`).
4. **`HAL_FDCAN_RxFifo0Callback`** (ISR): dispatches every incoming frame to both `LWS_ProcessFrame` and `CAN_Process_IncomingFrame`. All three FDCAN instances share the same callback.

### Key constants (tune these for the physical hardware)

| Constant | Location | Meaning |
|---|---|---|
| `STEPPER_MAX_SPEED` | `stepper.h` | Max step rate (steps/s). Increase until motor loses steps, then back off 20%. |
| `STEPPER_ACCELERATION` | `stepper.h` | Step rate² ramp. Decrease if motor vibrates on ramps. |
| `REDUCTORA` | `main.c` | Gearbox + sprocket ratio. Multiply by drive-chain reduction when gear ratio changes. |
| `STEPS_POR_REVOLUCION` | `main.c` | Microstepping × 200 full steps/rev. Must match stepper driver DIP switches. |
| `ANGULO_LIMITE_MOTOR` | `main.c` | Soft limit for commanded angle (60°). |
| `ANGULO_LIMITE_EMERGENCIA` | `main.c` | Hard limit; motor is cut and firmware halts if exceeded (70°). |

## Branch & PR workflow

All work goes through feature branches off `dev`. Never commit directly to `dev` or `main`.

```
feat/<n>-<short-title>   # new functionality
fix/<n>-<short-title>    # bug fix
```

The next number for each type = last **closed** GitHub issue of that label + 1.  
Pushing a new branch opens a tracking issue automatically (GitHub Actions). PRs must target `dev` and include `Closes #<issue-number>` in the description. `main` receives merges from `dev` only after bench/HIL validation.
