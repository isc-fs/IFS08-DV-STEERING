# STEERING — Bench tests (run by hand)

Procedures the operator runs on the actual board + stepper + LWS to
validate everything the host unit tests can't reach. The host suite
(`tests/host/`) already covers all the pure parsing / math; these
bench tests cover anything that touches a physical pin, the bus, or
the motor.

**Prerequisite for every test below**: STEERING board flashed with the
latest `feat/3-status-frame-enable-svc` build, USB cable to a host
running a serial terminal at any baud (USB CDC is rate-agnostic; pick
115200 on the host side), CAN bus terminated at both ends, 12 V to
the stepper driver, motor coupled to whatever you're rotating.

Note about the teammate's `dev` branch: the merged firmware has the
button-and-sine **test mode disabled** (`D3` is hardwired active per
the comments). Holding `D3` no longer runs the sine sweep — it only
triggers LWS calibration on boot. Mention this if anything looks
"stuck" at startup.

---

## P1 — power-on, USB CDC, LWS calibration

**Goal**: confirm the board boots, CDC log works, and LWS calibration
runs when D3 is held at reset.

| # | Action | Expected |
|---|---|---|
| 1 | Power-cycle the board with `D3` **not** pressed. | D5 LED off after boot. CDC log shows no calibration messages. CAN sniffer shows `0x500` frames every ~50 ms (the 20 Hz driving-dynamics TX). |
| 2 | Open the serial terminal (USB CDC, any baud). | Each second you should see at least one `coherence: motor=... lws=... diff=... ok` line (the slow check fires every 500 ms). |
| 3 | Reset the board with `D3` pressed at power-up. | D5 LED flashes 20 times at ~30 ms cycle. CDC shows the 4 calibration lines (`Calibration LWS...`, `1/2: calibration reset OK`, `2/2: zero locked in OK`, `=== calibration done ===`). Volante must be straight before pressing D3. |
| 4 | After P1.3 finishes, rotate the wheel by hand and watch the CDC. | The `coherence:` lines show the LWS angle changing. Motor doesn't move because `gCanSystem.motorStart` is 0. |

**Pass**: 4/4 rows match. CDC log readable and complete.

---

## P2 — CAN reception: motor enable + angle command

**Goal**: confirm the board reacts to CAN `0x10` (motor enable) and
CAN `0x20` (angle command) and that `gCanSystem` updates correctly.

Set-up: any CAN tool that can inject standard frames on the same bus.
Easiest with SocketCAN: `cansend can0 010#01`, etc.

| # | Action | Expected |
|---|---|---|
| 1 | Send `010#00` (motor disable). | D6 LED off. Wheel free to turn by hand (motor de-energised). |
| 2 | Send `010#01` (motor enable). | D6 LED on. After ~1 s of homing, wheel held at 0° per LWS. CDC prints `Done\nFinal angle: <near-zero> deg`. |
| 3 | Send `020#1027 0000` (= int32 LE `0x00002710` = 10000 → +100°). | Wheel rotates to +100° in <2 s. CDC's coherence line stabilises near `motor=+100 lws=+100 diff=~0 ok`. |
| 4 | Send `020#D8FF FFFF` (= int32 LE `0xFFFFFFD8` = -40 → -0.4°). | Wheel moves near 0°. |
| 5 | Send `020#0000 0000` (zero). | Wheel returns to 0°. |
| 6 | Send `020#8813 0000` (= +50°), wait 1 s, then `020#7CEC FFFF` (= -50°), wait 1 s. | Wheel swings between +50 and -50, no overshoot >2°, no fault. |

**Pass**: D6 toggles correctly, wheel tracks every command within ±2°, coherence log shows `ok` after each move.

---

## P3 — STEERING → uDV: the `0x500` feedback frame

**Goal**: confirm the teammate's `canSendDrivingDynamics1` is on the
bus at 20 Hz with the right scaling.

Set-up: same as P2, plus `candump -L can0,500:7FF` to filter just
`0x500`.

| # | Action | Expected |
|---|---|---|
| 1 | Quiescent (motor disabled, no command). | `0x500` arrives every ~50 ms. 8 bytes total. Byte 2 = `actual` (int8 × 0.5 deg/bit, current LWS angle). Byte 3 = `target` (int8 × 0.5 deg/bit, last commanded angle). Other bytes 0. |
| 2 | Manually rotate the wheel to +30° and hold. | Byte 2 of `0x500` reads `0x3C` (60 × 0.5 = +30 deg). Byte 3 still 0 (no command issued). |
| 3 | Send `020#1027 0000` (cmd +100°). | After settling: byte 2 reads `0xC8` (200 × 0.5 = +100 deg), byte 3 reads `0xC8` too. |
| 4 | Send `020#7CEC FFFF` (cmd -50°). | After settling: bytes 2 and 3 both read `0xCE` (signed int8 -50 × 2 = -100 → 0x9C). Actually -50 × 2 = -100 → int8 0x9C. Both bytes should match if motor follows. |

**Pass**: cadence steady at ~20 Hz, bytes 2/3 track LWS and command per the int8×0.5 deg/bit scaling.

---

## P4 — coherence check, the new feature

**Goal**: confirm the new periodic stepper-vs-LWS check fires when
they diverge and clears when they agree.

Set-up: same as P2, plus you need a way to *induce* a divergence
(otherwise the check always reads `ok`). Easiest options, ordered by
effort:
- **A**: physically slip the coupling between the stepper shaft and
  the wheel (or hold the wheel while the motor steps). The motor
  counts steps it thinks it took; the LWS sees no real movement.
- **B**: yank the LWS connector during a move (the parser then sees
  the sentinel 0x7FFF and the check sits out — coherence skips the
  iteration). Less interesting, mostly tests the "data invalid" gate.

| # | Action | Expected |
|---|---|---|
| 1 | Run any of P2 step 3-6 (sweep wheel to a known angle). | CDC streams `coherence: motor=X lws=Y diff=Z ok` once per 500 ms while idle. `Z` is well under 5°. ERR_STATUS LED off. |
| 2 | **A**: physically hold the wheel while sending `020#5800 0000` (+8°). | Stepper "moves" but LWS doesn't follow. After settling: CDC prints `coherence: motor=+8.0 lws=+0.X diff=+7.X FAIL`. ERR_STATUS LED turns on. |
| 3 | Release the wheel, send `020#0000 0000` (return to 0). | After settling: CDC prints `... diff=~0 ok`. ERR_STATUS LED turns off. |
| 4 | Repeat 2 with a larger discrepancy (hold wheel + cmd +30°). | `diff` of ~30°, FAIL, ERR_STATUS on. **Motor does NOT cut.** That's checkMaxAngle's job (>70°), not coherence's. |
| 5 | **B**: while a command is active, briefly disconnect the LWS CAN connector. | The `coherence` line stops appearing (data invalid → skipped). When you reconnect: line returns. No fault is raised because we don't have valid data to compare against. |

**Pass**: 4/5 (P4.5 is informative; the firmware's behaviour of staying silent on invalid LWS is intentional). The check ONLY raises ERR_STATUS, never kills the motor.

---

## P5 — emergency cut-off (the old check)

**Goal**: verify `checkMaxAngle` still cuts power above ±70° absolute
LWS reading, and that the fault state is unrecoverable without a
power-cycle.

⚠️ Use a stepper coupling that **can slip**, or have a hand on the
power switch. The firmware will keep the motor energised right up
until the cutoff fires.

| # | Action | Expected |
|---|---|---|
| 1 | With motor enabled (010#01), command `020#1840 0000` (+165°). The wheel will physically rotate toward +165°. **Be ready to cut power if anything binds.** | When LWS crosses ±70°, D6 drops, motor de-energises. CDC prints `Emergency angle exceeded, killing motor`. D5 starts a fast blink (~10 Hz). Firmware is stuck in the blink loop forever. |
| 2 | Try to send another `020#0000 0000` to recover. | Nothing happens. The fast-blink while(1) loop never exits. Only a power-cycle clears it. |
| 3 | Power-cycle, then redo from P2.2 to confirm normal operation returns. | D6 LED on after homing, normal tracking resumes. |

**Pass**: cutoff fires at ±70° (give or take the dead time), firmware halts as designed, power-cycle recovers.

---

## P6 — motor in-motion indicator (D4)

**Goal**: confirm the teammate's D4 motion indicator is wired and
pulses correctly.

| # | Action | Expected |
|---|---|---|
| 1 | Motor idle. | D4 LED off. |
| 2 | Send `020#1027 0000` (+100°) and observe D4 during the move. | D4 turns ON for the duration of the move (`stepperIsMoving()` is true) and OFF once the wheel settles. |
| 3 | Send a long sweep with quick reversals (e.g. cycle ±50° at ~1 Hz with three rapid commands). | D4 blinks roughly in sync with each leg of the move. |

**Pass**: D4 mirrors `stepperIsMoving()` state in real time.

---

## P7 — stepper tuning regression

**Goal**: confirm the trapezoidal profile hasn't regressed.

| # | Action | Expected |
|---|---|---|
| 1 | From homed position, send `020#5208 0000` (+21.3°). | Move completes in well under 1 s with no audible skipping. |
| 2 | From the same position, send `020#A410 0000` (+42.7°). | Time roughly doubles (linear scaling of move time at low angles). |
| 3 | Send `020#1027 0000` (+100°) immediately followed by `020#F0D8 FFFF` (-100°). | Wheel reverses cleanly without overshoot or stall. CDC `coherence` line reads `ok` after each settle. |

**Pass**: moves complete, no audible step loss, coherence stays `ok`.

---

## P8 — full mission cycle (integration smoke)

**Goal**: confirm an end-to-end "uDV asks for a sequence, STEERING
delivers, coherence reports clean".

Set-up: uDV on the same bus running `feat/14-bridge-parse-fixes`.
Skip if you only have a CAN tool; this requires both boards.

| # | Action | Expected |
|---|---|---|
| 1 | uDV powered up, micro-ROS agent running on host. | uDV publishes `/steering/angle_sensor`, `/steering/angle_actual`, `/steering/angle_target`, etc. STEERING's coherence log on CDC shows `ok`. |
| 2 | `ros2 service call /activate_steering std_srvs/srv/SetBool "{data: true}"`. | uDV transmits `0x10 = 1` → STEERING homes → D6 on. |
| 3 | `ros2 topic pub --once /steering/cmd std_msgs/msg/Float32 "{data: 25.0}"`. | uDV sends `0x20` → STEERING moves to +25°. `/steering/angle_sensor` (LWS via uDV) shows +25°. `/steering/angle_target` (uDV's view of teammate's `0x500` byte 3) shows +25°. STEERING's CDC: `coherence: motor=+25 lws=+25 diff=~0 ok`. |
| 4 | Repeat step 3 with -25°, +60°, -60°. | All four match within ±1°, coherence stays `ok`. |
| 5 | `ros2 service call /activate_steering std_srvs/srv/SetBool "{data: false}"`. | uDV sends `0x10 = 0` → STEERING de-energises D6. |

**Pass**: every command round-trips through both boards within ±1°, no faults raised, no IMU jitter on uDV's `/imu/data_raw`.

---

## Recovery / quick reference

- **Stuck in fast-blink (D5 ~10 Hz)?** Power-cycle. That's either the emergency-angle cutoff (P5) or the homing-failed branch.
- **No `0x500` on the bus?** STEERING is in the fault loop, or `canBusInit` failed, or CAN_H/L wiring is bad. Check D6 first.
- **`coherence: motor=... lws=... diff=... FAIL` constantly?** Either the LWS calibration is stale (redo P1.3) or the coupling has slipped (re-home with P2.1 + P2.2).
- **Coherence never appears in CDC?** The motor is moving (`stepperIsMoving()` true); the check is gated on idle. Wait for the wheel to settle.

## What the host tests already cover (so you don't need to bench them)

- LWS frame parsing: all 8 status combinations, full angle sweep, full speed byte range, sentinel handling, wrong CAN ID rejection.
- CAN protocol parsing: all 256 motor-byte values, angle sweep -1000..+1000 deg, byte order, unknown ID safety.
- Degrees ↔ steps math: full -360..+360 sweep with multiple offsets, round-trip closure, monotonicity, sign symmetry.

Run `make run` in `tests/host/` after every code change before flashing.
