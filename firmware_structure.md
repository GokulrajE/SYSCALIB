# MARS Firmware Structure Reference
**Firmware path:** `C:\marsfireNonIMU\marsfire\marsfire\`
**Device:** MARS-HOMER | **Version:** h1.0.2 | **Platform:** Arduino DUE (ARM, 12-bit PWM)

---

## File Map

| File               | Role                                                        |
|--------------------|-------------------------------------------------------------|
| `marsfire.ino`     | Entry point — `setup()` and `loop()`                        |
| `variable.h`       | ALL global variables, pin defines, constants, enums         |
| `controllaw.ino`   | PWM generation, PD controller, trajectory, motor output     |
| `robhumkindyn.ino` | Gravity compensation torque (polynomial kinematics)         |
| `misc.ino`         | Sensor reads, encoder angles, button handling, hardware init|
| `datacomm.ino`     | Serial packet RX/TX, command dispatch, stream output        |
| `safety.ino`       | Error detection, angle limits, heartbeat watchdog           |
| `controller.ino`   | Legacy/archived code (commented out, not active)            |
| `CustomDS.h/.cpp`  | `Buffer` and `OutDataBuffer4Float` data structures          |
| `SerialReader.h/.cpp` | Bluetooth serial packet parser (state machine)           |

---

## Hardware Pins (variable.h)

| Signal        | Pin | Notes                              |
|---------------|-----|------------------------------------|
| MOTOR_PWM     | 37  | 12-bit analog PWM (0–4095)         |
| MOTOR_ENABLE  | 38  | HIGH = enabled                     |
| MOTOR_DIR     | 39  | LOW = forward, HIGH = reverse      |
| LASER_PIN     | 28  |                                    |
| SAFETY_PIN    | 40  |                                    |
| MARS_BUTTON   | 20  |                                    |
| ENC1A/B       | 2,3 | Main joint encoder (53:1 gearbox)  |
| ENC2A/B       | 4,5 |                                    |
| ENC3A/B       | 6,7 |                                    |
| ENC4A/B       | 8,9 |                                    |
| LOADCELL1     | 14,15 (DOUT/SCK) | HX711 ADC              |
| LOADCELL2     | 16,17 (DOUT/SCK) |                        |
| Bluetooth     | SoftwareSerial(0,1) | `bt` object            |
| IMU1          | Wire  | MPU6050 `mpu`                    |
| IMU2,3        | Wire1 | MPU6050 `mpu2`, `mpu3`          |

---

## Constants (variable.h)

### Motor / PWM
| Constant         | Value  | Meaning                             |
|------------------|--------|-------------------------------------|
| MOTOR_T2I        | 3.35   | A/Nm — torque to current            |
| MOTOR_TORQ_CONST | 3.7153 | Nm/A — current to torque            |
| PWMRESOLN        | 12     | PWM bit resolution                  |
| MINPWM           | 410    | 10% of 4095 — minimum active PWM   |
| MAXPWM           | 3686   | 90% of 4095 — maximum PWM          |
| MAX_CURRENT      | 10     | Amps — full-scale motor current     |

### Control Law
| Constant              | Value | Meaning                              |
|-----------------------|-------|--------------------------------------|
| POS_ERROR_CAP         | 10.0° | Error cap (not currently enforced)  |
| POS_ERROR_DIFF_LIMIT  | 30°   | Error scale denominator             |
| INTEGRATOR_LIMIT      | 4.0   | Anti-windup limit                   |
| POS_CTRL_DBAND        | 0     | Deadband (disabled)                 |
| POSITION_TARGET_MIN   | -120° | Minimum allowed target              |
| POSITION_TARGET_MAX   | +20°  | Maximum allowed target              |
| POSITION_RATE_LIMIT   | 5°/s  | Max omega1 to accept new target     |
| MARS_GRAV_COMP_ADJUST | 1.5   | Gravity comp multiplier             |
| MIN_TARGET_DUR        | 2.0 s | Minimum trajectory duration         |
| SAFETY_DAMP_VEL_TH   | 10°/s | Velocity threshold for damping      |
| SAFETY_DAMP_VALUE     | 20    | PWM/(deg/s)^2 damping coefficient   |
| MAXDELPWM             | 40    | Max PWM delta (defined, not used)   |

### Angle Limits (safety.ino enforces these)
| Joint | Min     | Max     |
|-------|---------|---------|
| theta1| -100°   | +10°    |
| theta2| -45°    | +45°    |
| theta3| -160°   | +160°   |
| theta4| -300°   | +300°   |

### Encoder Conversion
| Encoder | Max Count       | Deg/Count              |
|---------|-----------------|------------------------|
| ENC1    | 4×4096×53       | 0.25×0.00166 (≈0.000415°) |
| ENC2–4  | 4×1024          | 0.25×0.3515625°        |

---

## Control Types (variable.h)

```c
#define NONE      0x00   // Motor disabled
#define POSITION  0x01   // PD position servo with gravity compensation
```
Global: `byte ctrlType = NONE;`

Transitions enforced in `setControlType()` (controllaw.ino):
- Any mode → NONE: always allowed
- NONE → POSITION: allowed
- POSITION → POSITION: blocked (must go through NONE first)

---

## Limb Types

```c
#define NOLIMB  0x00
#define RIGHT   0x01
#define LEFT    0x02
```
`limbAngleScale` and `limbControlScale` flip to ±1.0 depending on limb.

---

## Serial Protocol (datacomm.ino + SerialReader)

### Incoming Command IDs

| ID   | Constant           | Action                                |
|------|--------------------|---------------------------------------|
| 0x00 | GET_VERSION        | Reply with fw version string          |
| 0x01 | RESET_PACKETNO     | Reset packet counter and run time     |
| 0x02 | SET_LIMB           | Set RIGHT/LEFT/NOLIMB                 |
| 0x03 | CALIBRATE          | Zero encoders using IMU angle         |
| 0x04 | START_STREAM       | Begin SENSORSTREAM output             |
| 0x05 | STOP_STREAM        | Stop output stream                    |
| 0x06 | SET_CONTROL_TYPE   | Switch control mode (payload byte)    |
| 0x07 | SET_CONTROL_TARGET | Set position target (4 floats)        |
| 0x08 | SET_DIAGNOSTICS    | Switch to DIAGNOSTICS stream          |
| 0x80 | HEARTBEAT          | Keep-alive (updates `lastRxdHeartbeat`)|

### SET_CONTROL_TARGET Payload (4 floats = 16 bytes)
| Float index | Variable  | Meaning                         |
|-------------|-----------|----------------------------------|
| 0           | strtPos   | Start position (degrees)        |
| 1           | strtTime  | Delay before move starts (s, ≤0)|
| 2           | target    | Goal angle (degrees)            |
| 3           | tgtDur    | Move duration (s, min 2.0)      |

### Outgoing Packet Format (Bluetooth)
```
0xFF 0xFF | length | status | errByte0 | errByte1 | additionalInfo
| packetNo (2 bytes) | runTime (4 bytes)
| floats (sensor stream) | checksum
```

### SENSORSTREAM Floats (in order)
`theta1, theta2, theta3, theta4, imuTheta1, imuTheta2, imuTheta3, imuTheta4, epForce, target, desired, control(PWM)`

### DIAGNOSTICS extra floats (appended)
`err(P term), errdiff(D term), errsum(P+D), marsGCTorque, omega1`

---

## Main Loop Flow (marsfire.ino)

```
loop():
  1. checkHeartbeat()          — safety.ino: error if no HB for 5s
  2. updateSensorData()        — misc.ino:   read encoders, IMU, force, buttons
  3. handleErrors()            — safety.ino: check angle limits, jump errors
  4. updateControlLaw()        — controllaw.ino: compute & send PWM
  5. writeSensorStream()       — datacomm.ino: send BT packet
  6. readHandleIncomingMessage()— datacomm.ino: parse BT commands
  7. handleSerialUSBCommands() — datacomm.ino: USB debug ('1' prints version)
```

---

## Control Law Flow (controllaw.ino)

### POSITION mode (full path)
```
getDesiredPositionValue()
  → minimum-jerk trajectory: 6t^5 - 15t^4 + 10t^3
  → desired = strtPos + (target - strtPos) * mjt(elapsed/tgtDur)
  → clamped to [POSITION_TARGET_MIN, POSITION_TARGET_MAX]

controlPosition()
  error     = desired - actual
  P         = 1.5 * error
  D         = 7.8 * (error - prev_error)
  I         = 0  (Ki = 0)
  ctrlScale = sigmoid-based gain (smoothly 0→1 based on error magnitude)
  return    = ctrlScale * (P + D)

marsGCTorque = 1.5 * limbControlScale
               * getMarsGravityCompensationTorque() / 3.35

_currI   = marsGCTorque + limbControlScale * controlPosition()

convertCurrentToPWM(_currI)
  sign = sign(_currI)
  PWM  = sign * map(|_currI|, 0, 10, 410, 3686)

dampenControlForSafety(PWM)
  PWM -= limbControlScale * 20 * sign(omega1) * (omega1/5)^2

clip to [-3686, +3686]

sendPWMToMotor(PWM)
  PWM > 0 → DIR=LOW,  write |PWM| to pin 37
  PWM < 0 → DIR=HIGH, write |PWM| to pin 37
  ENABLE = HIGH
```

### NONE mode
```
if prevPWM == 0: MOTOR_ENABLE = LOW
clear err, errdiff, errsum
control = 0
```

---

## Gravity Compensation (robhumkindyn.ino)

8-parameter polynomial fit:
```
tau = c0*cos(θ1) + c1*sin(θ1) + c2*cos(θ2)*sin(θ1)
    + c3*sin(θ2)*sin(θ1) + c4*cos(θ3)*sin(θ1)
    + c5*sin(θ3)*sin(θ1) + c6*cos(θ4)*sin(θ1)
    + c7*sin(θ4)*sin(θ1)
```
Parameters (marsGCParam[]):
`[-0.00423728, -1.18992423, 3.74296361, 1.19731609, 1.99763005, 0.24580473, -0.16474236, 1.30690941]`

Robot dimensions: L1 = 0.475 m, L2 = 0.291 m

---

## Error / Safety System (safety.ino + variable.h)

| Error Flag         | Bit    | Trigger                                     |
|--------------------|--------|---------------------------------------------|
| NOHEARTBEAT        | 0x0001 | No BT heartbeat for >5 seconds              |
| ANG1MISMATCHERR    | 0x0002 | Encoder vs IMU mismatch > 20° for 0.5s      |
| ANG234MISMATCHERR  | 0x0004 | Same for joints 2–4                         |
| ANG1JUMPERR        | 0x0008 | Sudden theta1 jump > 3.5° in one loop tick  |
| ANG234JUMPERR      | 0x0010 | Same for joints 2–4                         |
| ANG1LIMITERR       | 0x0020 | theta1 outside [-100°, +10°]                |
| ANG234LIMITERR     | 0x0040 | theta2/3/4 outside limits                   |

`fatalError = true` disables motor and blocks control commands.
`deviceError.num` is sent in every outgoing packet.

---

## Key Global Variables (variable.h)

| Variable         | Type    | Purpose                                    |
|------------------|---------|--------------------------------------------|
| ctrlType         | byte    | Current control mode                       |
| currLimb         | byte    | RIGHT / LEFT / NOLIMB                      |
| calib            | byte    | NOCALIB / YESCALIB                         |
| stream           | bool    | Whether BT stream is active                |
| target           | float   | Commanded angle target (degrees)           |
| strtPos          | float   | Trajectory start position                  |
| initTime         | float   | Absolute time trajectory starts (s)        |
| tgtDur           | float   | Trajectory duration (s)                    |
| theta1–4         | float   | Current joint angles (degrees)             |
| omega1–4         | float   | Angular velocities (deg/s)                 |
| imuTheta1–4      | float   | IMU-measured angles (degrees)              |
| actual           | Buffer  | Circular buffer [current, prev] actual pos |
| desired          | Buffer  | Circular buffer [current, prev] desired pos|
| control          | Buffer  | Circular buffer of PWM output values       |
| err              | float   | P term (logged)                            |
| errdiff          | float   | D term (logged)                            |
| errsum           | float   | P+D sum (logged)                           |
| marsGCTorque     | float   | Gravity comp current command (A)           |
| pcKp/Kd/Ki       | float   | PD gains (1.5, 7.8, 0)                    |
| ctrlScale        | float   | Sigmoid-based gain scaler [0–1]            |
| limbAngleScale   | float   | ±1.0 per limb side                        |
| limbControlScale | float   | ±1.0 per limb side                        |
| epForce          | float   | Endpoint force from load cells (N)         |
| packetNumber     | uint16  | Outgoing packet counter                    |
| runTime          | ulong   | Milliseconds since RESET_PACKETNO          |
| delTime          | float   | Loop delta time (seconds)                  |
| lastRxdHeartbeat | float   | millis() of last received heartbeat        |
| deviceError      | uint16  | Bitmask of active errors                   |
| fatalError       | bool    | True = motor locked out                    |
