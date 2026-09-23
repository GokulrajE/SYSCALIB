/* variable.h
 * Global variables, pin definitions, and constants for
 * Encoder Validation Firmware (encCalib).
 *
 * Encoders under test:
 *   ENC1   (pins 2, 3)          — Maxon motor quadrature encoder (reference)
 *   ENC2   (pins 4, 5)          — Mini magnetic disc rotary encoder (quadrature)
 *   AS5600 (Wire, SDA=18, SCL=19)  — Magnetic absolute encoder (12-bit, 0–360 deg)
 *                                    Teensy 4.1: pins 18/19 = Wire (I2C0), not Wire1
 */

#include "Arduino.h"
#include <Encoder.h>
#include <Wire.h>

// ── Motor Pins ────────────────────────────────────────────────
#define MOTOR_PWM       37
#define MOTOR_ENABLE    39
#define MOTOR_DIR       41

// ── Encoder Pins ──────────────────────────────────────────────
#define ENC1A           2
#define ENC1B           3
#define ENC2A           4
#define ENC2B           5

// Degrees per quadrature count
// ENC1: Maxon with 53:1 gearbox  →  360 / (4 * 4096 * 53)
// ENC2: 1024 PPR magnetic disc   →  360 / (4 * 1024)
#define ENC1COUNT2DEG   (0.25f * 0.00166f)
#define ENC2COUNT2DEG   (0.25f * 0.3515625f)

// ── AS5600 I2C ────────────────────────────────────────────────
#define AS5600_ADDR         0x36
#define AS5600_REG_ANGLE_H  0x0C   // high byte of 12-bit raw angle
#define AS5600_DEG_PER_CNT  (360.0f / 4096.0f)

// ── PWM Resolution ────────────────────────────────────────────
#define PWMRESOLN       12          // 12-bit → 0-4095
#define MINPWM          410         // 10% of 4095
#define MAXPWM          3686        // 90% of 4095

// ── Control Types ─────────────────────────────────────────────
#define NONE            0x00
#define POSITION        0x01
#define SPEED           0x02

// ── Safety Angle Limits (ENC1 degrees) ───────────────────────
#define ANGLE1_MIN      -3600.0f   // 10 full rotations — allows speed-test return journey
#define ANGLE1_MAX      +3600.0f

// ── Position Control ──────────────────────────────────────────
#define PC_KP           250.0f     // PWM / deg
#define PC_KD           5.0f       // PWM / (deg/s)
#define SETTLE_DBAND    2.0f       // deg  — deadband: motor stops here
#define TGT_DURATION_MS 2000UL    // ms   — minimum-jerk trajectory duration
#define SAFETY_DAMP_VALUE 3.0f    // PWM / (omega/5)^2 — velocity damping, scaled for direct PWM
#define PWM_SLEW_RATE   60.0f     // max PWM change per 10 ms tick (0→MAXPWM in ~620 ms)

// Random position target range (ENC1 degrees)
#define POS_RAND_MIN    -90.0f
#define POS_RAND_MAX    +90.0f

// ── Auto Mode ─────────────────────────────────────────────────
#define AUTO_NONE        0x00
#define AUTO_RANDOM      0x01
#define AUTO_INCREMENT   0x02
#define AUTO_SPEED       0x03
#define AUTO_INTERVAL_MS 5000UL   // ms between targets
#define AUTO_DURATION_MS 60000UL  // 60s total for random mode
#define AUTO_INC_STEP    10.0f    // degrees per step
#define AUTO_MIN_ANGLE   0.0f
#define AUTO_MAX_ANGLE   350.0f   // stay below ANGLE1_MAX to avoid safety trip on overshoot
#define AUTO_RAND_RANGE  50.0f    // random targets stay within ±50° of current position

// ── Auto Speed Test ───────────────────────────────────────────
#define AUTO_SPEED_HOLD_MS     4000UL   // hold each speed for 4 s
#define AUTO_SPEED_DURATION_MS 60000UL  // total test duration

// ── Heartbeat ─────────────────────────────────────────────────
#define HEARTBEAT_TIMEOUT_MS 5000UL

// ── Speed Control ─────────────────────────────────────────────
#define SPEED_HOLD_MS   3000UL     // ms — hold each random PWM before changing
#define SPEED_PWM_MIN   450    // signed PWM lower bound
#define SPEED_PWM_MAX   1500      // signed PWM upper bound

// ── Serial Stream Interval ────────────────────────────────────
#define STREAM_MS       10UL       // ms — 100 Hz

// ─────────────────────────────────────────────────────────────
// Global Objects
// ─────────────────────────────────────────────────────────────

Encoder enc1(ENC1A, ENC1B);
Encoder enc2(ENC2A, ENC2B);

// ── Encoder Angles (degrees) ──────────────────────────────────
float theta1     = 0.0f;   // ENC1  — Maxon motor encoder
float theta1Prev = 0.0f;
float theta2     = 0.0f;   // ENC2  — Magnetic disc rotary
float theta3       = 0.0f;   // AS5600 — unwrapped accumulated angle (deg)
float theta3Raw    = 0.0f;   // AS5600 — last offset-corrected single-turn reading ([-180,180])
float theta3Offset = 0.0f;   // AS5600 raw reading at startup (zeroed out)
float omega1     = 0.0f;   // ENC1 angular velocity (deg/s)

// ── Control State ─────────────────────────────────────────────
byte  ctrlType       = NONE;
float targetAngle    = 0.0f;   // POSITION: commanded target angle (deg)
float desiredAngle   = 0.0f;   // POSITION: trajectory output
float strtAngle      = 0.0f;   // POSITION: trajectory start angle
int   targetSpeedPWM = 0;      // SPEED: current random PWM value
float controlPWM     = 0.0f;   // PWM sent to motor this tick
float posErr         = 0.0f;   // position error (deg)
float prevErr        = 0.0f;

// ── Timing ────────────────────────────────────────────────────
unsigned long nowMs      = 0;
unsigned long prevMs     = 0;
float         delTime    = 0.0f;  // seconds

// ── Trajectory / Settle ───────────────────────────────────────
unsigned long tgtStartMs    = 0;
unsigned long tgtDurationMs = TGT_DURATION_MS;  // adaptive — scaled by distance
unsigned long settleStartMs = 0;
bool          inDeadband    = false;

// ── Speed Hold ────────────────────────────────────────────────
unsigned long speedStartMs  = 0;

// ── Stream Timer ──────────────────────────────────────────────
unsigned long lastStreamMs  = 0;

// ── Safety ───────────────────────────────────────────────────
bool safetyTripped = false;

// ── Auto Mode State ───────────────────────────────────────────
byte          autoMode        = AUTO_NONE;
unsigned long autoStartMs     = 0;
unsigned long lastAutoMs      = 0;
float         incAngle        = 0.0f;

// ── Packet Counter ────────────────────────────────────────────
uint16_t      packetNumber    = 0;

// ── Heartbeat ─────────────────────────────────────────────────
unsigned long lastHeartbeatMs = 0;
bool          heartbeatEnabled = false;
