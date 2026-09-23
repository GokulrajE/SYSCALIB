/* encCalib.ino
 * Encoder Validation Firmware — Encoder Read + Position Control
 *
 * Encoders:
 *   ENC1 (pins 2,3)  — Maxon quadrature (reference, 53:1 gearbox)
 *   ENC2 (pins 4,5)  — Mini magnetic disc quadrature
 *   AS5600 (Wire)    — Magnetic absolute, 0–360 deg (SDA=18, SCL=19)
 *
 * Commands (serial monitor, 115200 baud, no line ending):
 *   p → POSITION mode (target = 0 deg)
 *   + → target +10 deg
 *   - → target -10 deg
 *   n → stop motor
 *   z → zero ENC1 & ENC2 (NONE mode only)
 *   r → reset safety flag (NONE mode only)
 *   h → help + CSV header
 *   1 → AUTO_RANDOM mode (random targets 0–360 deg, 60s)
 *   2 → AUTO_INCREMENT mode (0→360 deg in 10 deg steps)
 *   b → heartbeat (dashboard keepalive)
 *   v → version / status info
 */

#include "variable.h"

void setup() {
  SerialUSB.begin(115200);
  unsigned long t = millis();
  while (!SerialUSB && (millis() - t) < 3000);

  // Motor pins — start with motor off
  pinMode(MOTOR_ENABLE, OUTPUT);
  pinMode(MOTOR_DIR,    OUTPUT);
  pinMode(MOTOR_PWM,    OUTPUT);
  analogWriteResolution(PWMRESOLN);
  analogWriteFrequency(MOTOR_PWM, 1000);
  stopMotor();

  // AS5600 on Wire (SDA=18, SCL=19) — Teensy 4.1 I2C0
  Wire.begin();
  scanI2CBuses();
  initAS5600Offset();

  printHelp();
  printHeader();

  nowMs  = millis();
  prevMs = nowMs;
}

void loop() {
  nowMs   = millis();
  delTime = (float)(nowMs - prevMs) / 1000.0f;
  prevMs  = nowMs;

  handleSerialCommands();
  updateSensors();
  safetyCheck();
  updateControlLaw();
  updateAutoMode();
  checkHeartbeat();

  if ((nowMs - lastStreamMs) >= STREAM_MS) {
    streamData();
    lastStreamMs = nowMs;
  }
}
