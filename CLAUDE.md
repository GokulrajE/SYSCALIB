# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

**encCalib** — Teensy 4.1 Arduino firmware that drives a Maxon motor while simultaneously reading three encoders (ENC1 quadrature, ENC2 quadrature, AS5600 I2C absolute) on the same shaft, for encoder validation and comparison.

## Build & Upload

Open `encCalib/encCalib.ino` in Arduino IDE (Teensyduino). Select **Teensy 4.1** as the board and upload via USB. There is no `make`, CLI build, or test suite — the build is Arduino IDE only.

Serial monitor: **115,200 baud**, USB (`SerialUSB`). Press `h` after connecting for command help and CSV header.

## Architecture

### Main Loop (`encCalib.ino`)

```
loop():
  handleSerialCommands()  → RX single-char commands
  updateSensors()         → Read all three encoders
  safetyCheck()           → Stop motor if theta1 exceeds ±360°
  updateControlLaw()      → Compute and send PWM
  // streamData() is called inside sendPWMToMotor(), not here
```

### File Responsibilities

| File | Role |
|------|------|
| `variable.h` | All constants, pin defs, global variables — single source of truth |
| `controllaw.ino` | PD position control, direct-PWM speed control, motor output |
| `datacomm.ino` | RX serial commands, TX 50 Hz CSV stream |
| `misc.ino` | Sensor reads (ENC1, ENC2, AS5600 I2C with bus recovery) |
| `randomgen.ino` | Random position targets and speed PWM values |
| `safety.ino` | Angle limit check, sets `safetyTripped` flag |

### Control Modes

- **NONE (0x00):** Motor disabled (`MOTOR_ENABLE` LOW). Required intermediate state when switching between POSITION and SPEED.
- **POSITION (0x01):** PD controller. `error = targetAngle − theta1`. Motor stops when `|error| ≤ SETTLE_DBAND`. Manual target adjustment with `+`/`−` keys (±10° steps).
- **SPEED (0x02):** Open-loop direct PWM. Random value held for `SPEED_HOLD_MS` (3 s), then picks a new one.

### PD Position Control (key constants in `variable.h`)

```c
PC_KP        = 120.0f   // PWM/deg
PC_KD        = 8.0f     // PWM/(deg/s)
SETTLE_DBAND = 2.0f     // deg — deadband; motor stops inside this
MINPWM       = 410      // 10% of 4095 — ESCON driver minimum while enabled
MAXPWM       = 3686     // 90% of 4095
```

Control output is clipped to `[−MAXPWM, +MAXPWM]`. When non-zero, the motor always receives at least `MINPWM` magnitude (ESCON faults on 0% duty with ENABLE HIGH). Direction is handled by `MOTOR_DIR` pin; PWM magnitude is always positive.

### CSV Stream (50 Hz, printed inside `sendPWMToMotor()`)

```
TIME_MS, MODE, ENC1_DEG, ENC2_DEG, AS5600_DEG, TARGET_DEG, DESIRED_DEG, PWM, ERR_DEG, OMEGA_DEG_S
```

`DESIRED_DEG` is currently always equal to `TARGET_DEG` (trajectory planning not implemented). `OMEGA_DEG_S` is a raw finite difference of `theta1` — no filtering.

## Critical Constraints

**ESCON motor driver:** Never set `MOTOR_ENABLE HIGH` with 0% duty cycle — the driver will fault. `stopMotor()` pulls `MOTOR_ENABLE LOW` before zeroing PWM. All code paths respect this.

**Mode transitions:** POSITION → SPEED and SPEED → POSITION are blocked. Must go through NONE first (`n` key). `setControlType()` enforces this.

**AS5600 I2C:** Uses full STOP between write and read (`Wire.endTransmission(true)`). Repeated-start is unreliable on Teensy 4.1 with this sensor. Bus error code 4 triggers `Wire.end()` / `Wire.begin()` recovery. I2C error messages are throttled to once per second.

**AS5600 offset:** `theta3Offset` is recorded at startup by `initAS5600Offset()` and subtracted from all readings to produce a relative angle matching ENC1/ENC2 convention. Wraps into `[−180°, +180°]`. Cannot be reset mid-session (unlike quadrature encoders which reset with `z`).

**D-term on deadband exit:** When the motor leaves the deadband, `prevErr` is seeded with the current error on the first tick to avoid a derivative spike.

**ENC1 is the reference encoder** (Maxon, 53:1 gearbox, ~0.000415°/count). Safety limits and position control are based exclusively on `theta1`. ENC2 and AS5600 are logged for comparison only.

## Serial Commands

| Key | Action |
|-----|--------|
| `p` | POSITION mode, target = 0° |
| `+` / `−` | ±10° target step (POSITION only) |
| `s` | SPEED mode (auto random PWM) |
| `n` | NONE — motor off |
| `z` | Zero ENC1 & ENC2 (NONE only) |
| `r` | Clear safety flag (NONE only) |
| `d` | Print motor pin states |
| `h` | Print help + CSV header |
