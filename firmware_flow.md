# MARS Firmware Flow & Proposed Changes

## 1. Current PWM Flow (POSITION mode)

The firmware has two control types today: `NONE` (0x00) and `POSITION` (0x01).

### Step-by-step: Target Angle → PWM

```
Host sends SET_CONTROL_TARGET (4 floats):
  [strtPos, strtTime, target, tgtDur]
           |
           v
getDesiredPositionValue()           (controllaw.ino:226)
  Uses minimum-jerk trajectory:
  desired(t) = strtPos + (target - strtPos) * mjt((t - initTime) / tgtDur)
  mjt(t) = 6t^5 - 15t^4 + 10t^3   (smooth S-curve)
  Clamped to [-120°, +20°]
           |
           v
controlPosition()                   (controllaw.ino:80)
  error       = desired - actual
  P term      = Kp * error          (Kp = 1.5)
  D term      = Kd * d(error)/dt    (Kd = 7.8)
  I term      = 0  (Ki disabled)
  output      = ctrlScale * (P + D) [torque-like units]
           |
           v
Gravity compensation added:
  marsGCTorque = 1.5 * limbControlScale
                 * getMarsGravityCompensationTorque()
                 / MOTOR_T2I (3.35 A/Nm)
  _currI = marsGCTorque + limbControlScale * controlPosition()
           |
           v
convertCurrentToPWM(_currI)         (controllaw.ino:186)
  Linear map: 0 A → 410 PWM, 10 A → 3686 PWM
  Sign preserved for motor direction
           |
           v
dampenControlForSafety()            (controllaw.ino:162)
  Subtracts velocity-squared term:
  PWM -= limbControlScale * 20 * sign(omega1) * (omega1/5)^2
  Prevents runaway at high speed
           |
           v
Clip to [-3686, +3686]
           |
           v
sendPWMToMotor(pwm)                 (controllaw.ino:191)
  pwm > 0 → MOTOR_DIR = LOW  (forward),  write |pwm|
  pwm < 0 → MOTOR_DIR = HIGH (reverse), write |pwm|
  MOTOR_ENABLE = HIGH
```

### Key Constants

| Parameter         | Value  | Meaning                          |
|-------------------|--------|----------------------------------|
| Kp                | 1.5    | Proportional gain                |
| Kd                | 7.8    | Derivative gain                  |
| Ki                | 0      | Integral gain (disabled)         |
| MINPWM            | 410    | 10% of 4095 (12-bit)             |
| MAXPWM            | 3686   | 90% of 4095                      |
| MAX_CURRENT       | 10 A   | Full-scale current                |
| MOTOR_T2I         | 3.35   | A/Nm (torque-to-current)         |
| GRAV_COMP_ADJUST  | 1.5    | Gravity compensation multiplier  |
| SAFETY_DAMP_VALUE | 20     | PWM / (deg/sec)^2 damping coeff  |
| Position range    | -120°  to +20°  | Valid target window    |

---

## 2. Proposed New Firmware Flow: Two Control Types

### Control Types

| Type       | Value  | Description                                      |
|------------|--------|--------------------------------------------------|
| `NONE`     | 0x00   | Motor disabled (existing)                        |
| `POSITION` | 0x01   | PD position servo with gravity comp (existing)   |
| `SPEED`    | 0x02   | Direct PWM / speed command (new)                 |

---

### SPEED Mode Flow

```
Host sends SET_CONTROL_TARGET (4 floats, same packet format):
  tempArray[2] = signed PWM value  (range: -3686 to +3686)
  (other fields ignored in SPEED mode)
           |
           v
targetSpeedPWM = tempArray[2]      (new global variable in variable.h)
           |
           v
updateControlLaw() — SPEED case:   (controllaw.ino)
  _currPWM = targetSpeedPWM        (no PD, no gravity compensation)
           |
           v
dampenControlForSafety()           (same safety dampening still applied)
           |
           v
Clip to [-3686, +3686]
           |
           v
sendPWMToMotor(_currPWM)           (same motor output function)
```

Angle limits from `handleErrors()` still apply in SPEED mode — motor is cut if joint goes out of bounds.

---

## 3. Files to Change

### variable.h
1. Add `#define SPEED 0x02` after `#define POSITION 0x01`
2. Add `float targetSpeedPWM = 0.0;` near the other control variables

### controllaw.ino — `setControlType()`
Add a `case SPEED:` branch (same as POSITION, just sets ctrlType):
```cpp
case SPEED:
  ctrlType = ctype;
  targetSpeedPWM = 0.0;   // safe start
  break;
```

### controllaw.ino — `updateControlLaw()`
Add a `case SPEED:` branch:
```cpp
case SPEED:
  _currPWM = targetSpeedPWM;
  break;
```
(Safety dampening and clipping in the lines after the switch still apply.)

### controllaw.ino — `dampenControlForSafety()`
Add `case SPEED:` with same behaviour as POSITION:
```cpp
case SPEED:
  _bDamp = SAFETY_DAMP_VALUE;
  _vel = omega1 / 5.0;
  break;
```

### datacomm.ino — `SET_CONTROL_TARGET` handler
Add a SPEED branch after the existing POSITION range check:
```cpp
if ((ctrlType == SPEED) &&
    (isWithinRange(tempArray[2], (float)-MAXPWM, (float)MAXPWM) == false)) break;
// ...
if (ctrlType == SPEED) {
  targetSpeedPWM = tempArray[2];
} else {
  // existing POSITION target-setting code
  strtPos   = tempArray[0];
  strtTime  = tempArray[1];
  target    = tempArray[2];
  tgtDur    = tempArray[3];
  initTime  = runTime.num / 1000.0f + strtTime;
}
targetSetTime = runTime.num;
_cmdSet = 0x01;
```

---

## 4. How to Use SPEED Mode from Host

1. Send `SET_CONTROL_TYPE` with value `0x02` (SPEED).
2. Send `SET_CONTROL_TARGET` with 4 floats where `float[2]` is the desired PWM value:
   - Positive → forward direction
   - Negative → reverse direction
   - Range: -3686 to +3686 (0 = stop, ±3686 = full speed)
3. To stop: send `SET_CONTROL_TARGET` with `float[2] = 0`, then `SET_CONTROL_TYPE` with `0x00` (NONE).

> For random speed testing: generate a random signed value in [-MAXPWM, +MAXPWM] on the host and send it as `float[2]` of `SET_CONTROL_TARGET`.
