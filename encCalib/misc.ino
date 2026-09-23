/* misc.ino
 * Sensor update functions.
 * Reads ENC1, ENC2 (quadrature via Encoder library)
 * and AS5600 (magnetic absolute via I2C / Wire).
 *
 * Teensy 4.1 I2C bus mapping:
 *   Wire  (I2C0) — SDA=18, SCL=19   ← AS5600 is here
 *   Wire1 (I2C1) — SDA=17, SCL=16
 */

void initAS5600Offset() {
  theta3Offset = readAS5600();
  theta3       = 0.0f;
  theta3Raw    = 0.0f;
  SerialUSB.print("[AS5600] Zeroed at ");
  SerialUSB.print(theta3Offset, 2);
  SerialUSB.println(" deg absolute");
}

void updateSensors() {
  theta1Prev = theta1;

  theta1 = (float)enc1.read() * ENC1COUNT2DEG;
  theta2 = (float)enc2.read() * ENC2COUNT2DEG;

  // AS5600 angle unwrapping: accumulate incremental deltas so theta3 tracks
  // beyond ±180° without jumps (single-turn encoder has a wrap-around at ±180°).
  float rawNow = readAS5600() - theta3Offset;
  if (rawNow >  180.0f) rawNow -= 360.0f;
  if (rawNow < -180.0f) rawNow += 360.0f;
  float delta = rawNow - theta3Raw;
  if (delta >  180.0f) delta -= 360.0f;
  if (delta < -180.0f) delta += 360.0f;
  theta3Raw  = rawNow;
  theta3    += delta;

  if (delTime > 0.0f) {
    omega1 = (theta1 - theta1Prev) / delTime;
  }
}

// Read raw 12-bit angle from AS5600 and convert to degrees (0–360).
// Returns the previous value on I2C failure so the stream stays clean.
float readAS5600() {
  static unsigned long lastErrMs = 0;

  // Set register pointer — use full STOP (true) not repeated-start (false).
  // Repeated-start is unreliable on Teensy 4.1 Wire with some devices.
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(AS5600_REG_ANGLE_H);
  byte txErr = Wire.endTransmission(true);
  if (txErr != 0) {
    if ((millis() - lastErrMs) >= 1000UL) {
      SerialUSB.print("[I2C ERR] AS5600 tx failed, code=");
      SerialUSB.print(txErr);
      if (txErr == 4) SerialUSB.print(" (bus stuck — check pull-ups on SDA/SCL)");
      SerialUSB.println();
      lastErrMs = millis();
    }
    if (txErr == 4) {
      // Bus is locked — reset I2C peripheral to recover
      Wire.end();
      delayMicroseconds(100);
      Wire.begin();
    }
    return theta3;
  }

  // Read 2 bytes (0x0C = raw[11:8], 0x0D = raw[7:0])
  int nRx = Wire.requestFrom(AS5600_ADDR, 2);
  if (nRx < 2) {
    if ((millis() - lastErrMs) >= 1000UL) {
      SerialUSB.print("[I2C ERR] AS5600 short read, got ");
      SerialUSB.print(nRx);
      SerialUSB.println("/2 bytes");
      lastErrMs = millis();
    }
    while (Wire.available()) Wire.read();  // flush partial
    return theta3;
  }

  uint16_t raw = ((uint16_t)Wire.read() << 8) | Wire.read();
  raw &= 0x0FFF;
  return raw * AS5600_DEG_PER_CNT;
}

// Scan Wire and Wire1 at startup and print found device addresses.
void scanI2CBuses() {
  TwoWire* buses[]     = { &Wire, &Wire1 };
  const char* names[]  = { "Wire (SDA=18,SCL=19)", "Wire1(SDA=17,SCL=16)" };

  for (int b = 0; b < 2; b++) {
    SerialUSB.print("[I2C] Scanning ");
    SerialUSB.print(names[b]);
    SerialUSB.print(" ...");
    int found = 0;
    for (byte addr = 8; addr < 127; addr++) {
      buses[b]->beginTransmission(addr);
      if (buses[b]->endTransmission() == 0) {
        SerialUSB.print(" 0x");
        if (addr < 16) SerialUSB.print("0");
        SerialUSB.print(addr, HEX);
        found++;
      }
    }
    if (found == 0) SerialUSB.print(" none");
    SerialUSB.println();
  }
}

// Zero both quadrature encoders.
// AS5600 is absolute — it cannot be zeroed, its current reading is noted.
void zeroEncoders() {
  enc1.write(0);
  enc2.write(0);
  initAS5600Offset();   // resets theta3 and theta3Raw to 0
  theta1     = 0.0f;
  theta1Prev = 0.0f;
  theta2     = 0.0f;
  omega1     = 0.0f;
  posErr     = 0.0f;
  prevErr    = 0.0f;
  
  SerialUSB.print("[ZERO] ENC1 and ENC2 zeroed. AS5600 ref = ");
  SerialUSB.print(theta3, 2);
  SerialUSB.println(" deg (absolute, not zeroed)");
}
