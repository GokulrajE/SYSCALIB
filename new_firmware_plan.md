# Encoder Validation Firmware — Implementation Plan
**Project:** Encoder Validation (encCalib)
**Sketch path:** `d:\systematicCalibration\encCalib\`
**Goal:** Drive a Maxon motor through random position targets and random speed commands while simultaneously reading three encoders for comparison.

**No arm attached. No gravity compensation. No kinematics.**

---

## Purpose

Validate and compare three encoder types mounted on the same motor shaft:

| Label  | Encoder                        | Interface         | Variable |
|--------|-------------------------------|-------------------|----------|
| ENC1   | Maxon motor quadrature encoder | Quadrature (2,3)  | theta1   |
| ENC2   | Mini magnetic disc rotary      | Quadrature (4,5)  | theta2   |
| AS5600 | Magnetic absolute encoder      | Wire1 (SDA=18, SCL=19, 0x36) | theta3   |

---

## File Structure

```
encCalib/
├── encCalib.ino    — setup() and loop()
├── variable.h      — all pins, constants, globals
├── controllaw.ino  — POSITION PD + SPEED direct PWM
├── randomgen.ino   — random target / PWM generation
├── misc.ino        — ENC1, ENC2, AS5600 reads
├── datacomm.ino    — SerialUSB commands + CSV stream
└── safety.ino      — angle limits, motor cut-off
```

---

## Control Types

```c
#define NONE      0x00   // Motor off, idle
#define POSITION  0x01   // PD controller, auto random angle targets
#define SPEED     0x02   // Direct PWM, auto random speed values
```

---

## POSITION Mode

### Behaviour
- Picks a random target angle within `[POS_RAND_MIN, POS_RAND_MAX]`
- Drives motor using PD controller (direct PWM output — no current conversion, no gravity comp)
- Uses minimum-jerk trajectory over `TGT_DUR_MS` ms for smooth motion
- Once settled within `SETTLE_DBAND` for `SETTLE_MS` ms, picks the next random target automatically

### Control law
```
desired = strtAngle + (targetAngle - strtAngle) * mjt(elapsed / TGT_DUR_MS)
error   = desired - theta1
P       = PC_KP * error          (PC_KP = 20.0 PWM/deg)
D       = PC_KD * d(error)/dt    (PC_KD = 50.0 PWM/(deg/s))
PWM     = P + D
PWM     = clip(PWM, -MAXPWM, +MAXPWM)
→ sendPWMToMotor(PWM)
```

### Key constants (variable.h)
| Constant      | Value    | Meaning                              |
|---------------|----------|--------------------------------------|
| PC_KP         | 20.0     | Proportional gain (PWM/deg)          |
| PC_KD         | 50.0     | Derivative gain (PWM/(deg/s))        |
| POS_RAND_MIN  | -90.0°   | Random target lower bound            |
| POS_RAND_MAX  | +90.0°   | Random target upper bound            |
| SETTLE_DBAND  | 2.0°     | Deadband to declare "settled"        |
| SETTLE_MS     | 1500 ms  | Time to hold in deadband before next |
| TGT_DUR_MS    | 3000 ms  | Trajectory duration                  |

---

## SPEED Mode

### Behaviour
- Picks a random signed PWM value within `[SPEED_PWM_MIN, SPEED_PWM_MAX]`
- Writes it directly to the motor — no closed-loop control
- After `SPEED_HOLD_MS` ms, picks a new random PWM and repeats

### Control law
```
PWM = targetSpeedPWM           ← direct, no PD
PWM = clip(PWM, -MAXPWM, +MAXPWM)
→ sendPWMToMotor(PWM)
if (elapsed >= SPEED_HOLD_MS): pick new random PWM
```

### Key constants (variable.h)
| Constant      | Value   | Meaning                              |
|---------------|---------|--------------------------------------|
| SPEED_PWM_MIN | -2000   | Signed PWM lower bound               |
| SPEED_PWM_MAX | +2000   | Signed PWM upper bound               |
| SPEED_HOLD_MS | 3000 ms | Hold duration before next random PWM |

---

## Serial Communication (SerialUSB — USB, 115200 baud)

### RX — Single-character commands from serial monitor

| Key | Action                                        |
|-----|-----------------------------------------------|
| `p` | Start POSITION mode (random angle targets)    |
| `s` | Start SPEED mode (random PWM)                 |
| `n` | NONE — motor off                              |
| `z` | Zero ENC1 & ENC2 (NONE mode only)             |
| `r` | Reset safety flag (NONE mode only)            |
| `h` | Print help + CSV header                       |

Transition rule: must go to `n` (NONE) before switching between POSITION and SPEED.

### TX — 50 Hz CSV stream

```
TIME_MS, MODE, ENC1_DEG, ENC2_DEG, AS5600_DEG,
TARGET_DEG, DESIRED_DEG, PWM, ERR_DEG, OMEGA_DEG_S
```

| Column      | Description                                     |
|-------------|-------------------------------------------------|
| TIME_MS     | millis() since boot                             |
| MODE        | 0=NONE, 1=POSITION, 2=SPEED                     |
| ENC1_DEG    | Maxon motor encoder angle (deg)                 |
| ENC2_DEG    | Magnetic disc rotary angle (deg)                |
| AS5600_DEG  | Magnetic absolute encoder angle (0–360 deg)     |
| TARGET_DEG  | Current random position target (0 in SPEED mode)|
| DESIRED_DEG | Trajectory output angle (0 in SPEED mode)       |
| PWM         | PWM value sent to motor                         |
| ERR_DEG     | Position error = desired − theta1 (0 in SPEED)  |
| OMEGA_DEG_S | Angular velocity from ENC1 (deg/s)              |

---

## Safety (safety.ino)

| Check           | Limit           | Action                            |
|-----------------|-----------------|-----------------------------------|
| theta1 min/max  | ±720° (ENC1)    | Motor off, safetyTripped = true   |

- `safetyTripped` blocks all mode changes until user presses `r` in NONE mode
- `stopMotor()` called directly (not through `setControlType`) so it cannot be blocked

---

## PWM & Motor Constants

| Constant    | Value | Meaning                      |
|-------------|-------|------------------------------|
| PWMRESOLN   | 12    | 12-bit PWM (0–4095)          |
| MINPWM      | 410   | 10% of 4095 — motor deadband |
| MAXPWM      | 3686  | 90% of 4095 — max drive      |
| MOTOR_PWM   | pin 37 | PWM output                  |
| MOTOR_ENABLE| pin 38 | HIGH = enabled               |
| MOTOR_DIR   | pin 39 | LOW=forward, HIGH=reverse    |

---

## Encoder Constants

| Encoder | Pins | Conversion             | Notes                    |
|---------|------|------------------------|--------------------------|
| ENC1    | 2, 3 | 0.25 × 0.00166 °/count | Maxon + 53:1 gearbox     |
| ENC2    | 4, 5 | 0.25 × 0.3515625 °/count | 1024 PPR magnetic disc |
| AS5600  | Wire1 (SDA=18, SCL=19) | 360 / 4096 °/count | 12-bit absolute, 0–360° |

AS5600 I2C: bus `Wire1` (SDA=pin 18, SCL=pin 19), address `0x36`, register `0x0C` (2 bytes, MSB first, 12-bit).
Same physical bus as IMU1 in the MARS firmware.

---

## Decisions Made

| Question                          | Decision                                  |
|-----------------------------------|-------------------------------------------|
| Gravity compensation?             | No — no arm attached                      |
| Serial port?                      | SerialUSB (USB, serial monitor)           |
| Random seed?                      | `analogRead(A0)` — noise-based, true random |
| Encoder calibration at startup?   | No — zero manually with `z` command       |
| Speed mode direction?             | Both +/- (bi-directional)                 |
| Kinematics / limb model?          | Removed entirely                          |

---

## Implementation Status

| Step | Task                        | File            | Status  |
|------|-----------------------------|-----------------|---------|
| 1    | Pin/constant definitions    | variable.h      | Done    |
| 2    | Main loop                   | encCalib.ino    | Done    |
| 3    | Encoder reads (ENC1/2/AS5600) | misc.ino      | Done    |
| 4    | POSITION + SPEED control law | controllaw.ino | Done    |
| 5    | Random target + PWM gen     | randomgen.ino   | Done    |
| 6    | SerialUSB commands + CSV    | datacomm.ino    | Done    |
| 7    | Angle limit safety          | safety.ino      | Done    |
| 8    | Upload & test NONE → POSITION | —             | Pending |
| 9    | Upload & test NONE → SPEED    | —             | Pending |
| 10   | Tune PC_KP / PC_KD          | variable.h      | Pending |
| 11   | Log CSV and compare encoders | —              | Pending |
