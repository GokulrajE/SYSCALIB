/* datacomm.ino
 * SerialUSB communication:
 *   RX — single-character commands from serial monitor
 *   TX — CSV data stream + event debug messages
 *
 * CSV columns (printed every STREAM_MS ms):
 *   PKT,TIME_MS,MODE,AUTO,ENC1_DEG,ENC2_DEG,AS5600_DEG,
 *   TARGET_DEG,DESIRED_DEG,PWM,ERR_DEG,OMEGA_DEG_S
 */

// ── RX: Command handler ───────────────────────────────────────

void handleSerialCommands() {
  if (!SerialUSB.available()) return;
  char cmd = (char)SerialUSB.read();

  switch (cmd) {
    case 'n':
    case 'N':
      setControlType(NONE);
      SerialUSB.println("[STOP] Motor off");
      break;

    // ── POSITION mode — go to 0 deg ────────────
    case 'p':
    case 'P':
      if (safetyTripped) {
        SerialUSB.println("[CMD] Safety tripped — reset first (press 'r')");
        break;
      }
      if (setControlType(POSITION)) {
        setPositionTarget(0.0f);
        SerialUSB.println("[CMD] POSITION mode — target = 0 deg");
      }
      break;

    // ── Adjust position target ─────────────────
    case '+':
      if (ctrlType == POSITION) {
        setPositionTarget(constrain(targetAngle + 10.0f, ANGLE1_MIN, ANGLE1_MAX));
      } else {
        SerialUSB.println("[CMD] Enter POSITION mode first (press 'p')");
      }
      break;

    case '-':
      if (ctrlType == POSITION) {
        setPositionTarget(constrain(targetAngle - 10.0f, ANGLE1_MIN, ANGLE1_MAX));
      } else {
        SerialUSB.println("[CMD] Enter POSITION mode first (press 'p')");
      }
      break;

    // ── SPEED mode ─────────────────────────────
    case 's':
    case 'S':
      if (safetyTripped) {
        SerialUSB.println("[CMD] Safety tripped — reset first (press 'r')");
        break;
      }
      if (setControlType(SPEED)) {
        setRandomSpeedPWM();
        SerialUSB.println("[CMD] SPEED mode started");
      }
      break;

    // ── AUTO_RANDOM: random targets 0–360 deg, 60s ─────────
    case '1':
      if (safetyTripped) { SerialUSB.println("[CMD] Safety tripped"); break; }
      if (!setControlType(POSITION)) break;
      autoMode    = AUTO_RANDOM;
      autoStartMs = nowMs;
      lastAutoMs  = nowMs - AUTO_INTERVAL_MS;  // fire immediately
      incAngle    = AUTO_MIN_ANGLE;
      SerialUSB.println("[AUTO] Random mode started (60s, 0-360 deg)");
      break;

    // ── AUTO_INCREMENT: 0→360 in 10 deg steps every 1s ─────
    case '2':
      if (safetyTripped) { SerialUSB.println("[CMD] Safety tripped"); break; }
      if (!setControlType(POSITION)) break;
      autoMode    = AUTO_INCREMENT;
      autoStartMs = nowMs;
      lastAutoMs  = nowMs - AUTO_INTERVAL_MS;  // fire immediately
      incAngle    = AUTO_MIN_ANGLE;
      SerialUSB.println("[AUTO] Increment mode started (0->360 deg, 10 deg/step)");
      break;

    // ── AUTO_SPEED: random ±PWM, 4s each, 60s total ─────────
    case '3':
      if (safetyTripped) { SerialUSB.println("[CMD] Safety tripped"); break; }
      if (!setControlType(SPEED)) break;
      autoMode    = AUTO_SPEED;
      autoStartMs = nowMs;
      lastAutoMs  = nowMs;
      setRandomSpeedTestPWM();  // start first speed immediately
      SerialUSB.println("[AUTO] Speed test started (60s, random ±PWM, 4s/step)");
      break;

    // ── Heartbeat (dashboard keepalive) ────────
    case 'b':
    case 'B':
      lastHeartbeatMs  = nowMs;
      heartbeatEnabled = true;
      break;

    // ── Version / status info ───────────────────
    case 'v':
    case 'V':
      SerialUSB.print("[VER] encCalib v1.1 | PKT=");
      SerialUSB.print(packetNumber);
      SerialUSB.print(" | T=");
      SerialUSB.print(nowMs);
      SerialUSB.println(" ms");
      break;

    // ── Zero encoders ──────────────────────────
    case 'z':
    case 'Z':
      if (ctrlType != NONE) {
        SerialUSB.println("[CMD] Stop motor first (press 'n')");
      } else {
        zeroEncoders();
      }
      break;

    // ── Reset safety flag ──────────────────────
    case 'r':
    case 'R':
      if (ctrlType == NONE) {
        safetyTripped = false;
        SerialUSB.println("[CMD] Safety flag cleared");
      } else {
        SerialUSB.println("[CMD] Stop motor first (press 'n')");
      }
      break;

    // ── Pin state diagnostic ───────────────────
    case 'd':
    case 'D':
      SerialUSB.println("[DBG] --- Motor pin states ---");
      SerialUSB.print("  ENABLE (pin "); SerialUSB.print(MOTOR_ENABLE);
      SerialUSB.print(") = "); SerialUSB.println(digitalRead(MOTOR_ENABLE));
      SerialUSB.print("  DIR    (pin "); SerialUSB.print(MOTOR_DIR);
      SerialUSB.print(") = "); SerialUSB.println(digitalRead(MOTOR_DIR));
      SerialUSB.print("  ctrlType = "); SerialUSB.println(ctrlType);
      SerialUSB.print("  controlPWM = "); SerialUSB.println(controlPWM, 1);
      SerialUSB.print("  targetAngle = "); SerialUSB.println(targetAngle, 1);
      SerialUSB.print("  theta1 = "); SerialUSB.println(theta1, 3);
      SerialUSB.println("[DBG] PWM pin cannot be read back — check ESCON LED");
      break;

    // ── Help / header ──────────────────────────
    case 'h':
    case 'H':
      printHelp();
      printHeader();
      break;

    default:
      break;
  }
}

// ── TX: stream ───────────────────────────────────────────────

void streamData() {
  char buf[180];
  snprintf(buf, sizeof(buf),
    "%u,%lu,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.3f,%.3f,%d\n",
    packetNumber, nowMs, ctrlType, autoMode,
    theta1, theta2, theta3,
    targetAngle, desiredAngle, controlPWM,
    posErr, omega1,
    targetSpeedPWM);
  SerialUSB.print(buf);
  packetNumber++;
}

// ── Heartbeat check ───────────────────────────────────────────

void checkHeartbeat() {
  if (!heartbeatEnabled) return;
  if ((nowMs - lastHeartbeatMs) > HEARTBEAT_TIMEOUT_MS) {
    SerialUSB.println("[HB] Heartbeat timeout — dashboard disconnected?");
    lastHeartbeatMs = nowMs;  // throttle to once per timeout period
  }
}

// ── Auto mode updater ─────────────────────────────────────────

void updateAutoMode() {
  if (autoMode == AUTO_NONE) return;

  // ── AUTO_SPEED ────────────────────────────────────────────────
  if (autoMode == AUTO_SPEED) {
    if (ctrlType != SPEED) { autoMode = AUTO_NONE; return; }
    if ((nowMs - autoStartMs) >= AUTO_SPEED_DURATION_MS) {
      autoMode = AUTO_NONE;
      setControlType(NONE);
      SerialUSB.println("[AUTO] Speed test complete (60s)");
      return;
    }
    if ((nowMs - lastAutoMs) >= AUTO_SPEED_HOLD_MS) {
      lastAutoMs = nowMs;
      setRandomSpeedTestPWM();
    }
    return;
  }

  // ── POSITION-based modes ──────────────────────────────────────
  if (ctrlType != POSITION) return;
  if ((nowMs - lastAutoMs) < AUTO_INTERVAL_MS) return;

  lastAutoMs = nowMs;

  if (autoMode == AUTO_RANDOM) {
    if ((nowMs - autoStartMs) >= AUTO_DURATION_MS) {
      autoMode = AUTO_NONE;
      SerialUSB.println("[AUTO] Random sequence complete (60s)");
      return;
    }
    // Stay within ±AUTO_RAND_RANGE of current angle to avoid drastic movement
    float lo = constrain(theta1 - AUTO_RAND_RANGE, ANGLE1_MIN, ANGLE1_MAX);
    float hi = constrain(theta1 + AUTO_RAND_RANGE, ANGLE1_MIN, ANGLE1_MAX);
    float t  = lo + (float)random(0, (long)((hi - lo) * 10) + 1) / 10.0f;
    setPositionTarget(t);

  } else if (autoMode == AUTO_INCREMENT) {
    if (incAngle > AUTO_MAX_ANGLE) {
      autoMode = AUTO_NONE;
      SerialUSB.println("[AUTO] Increment sequence complete");
      return;
    }
    setPositionTarget(incAngle);
    incAngle += AUTO_INC_STEP;
  }
}

// ── Helpers ───────────────────────────────────────────────────

void printHeader() {
  SerialUSB.println("PKT,TIME_MS,MODE,AUTO,ENC1_DEG,ENC2_DEG,AS5600_DEG,"
                    "TARGET_DEG,DESIRED_DEG,PWM,ERR_DEG,OMEGA_DEG_S,SPEED_CMD");
}

void printHelp() {
  SerialUSB.println();
  SerialUSB.println("=== Encoder Validation Firmware (encCalib v1.1) ===");
  SerialUSB.println("  p → POSITION mode  (go to 0 deg, PD control)");
  SerialUSB.println("  + → increase target by 10 deg (POSITION mode)");
  SerialUSB.println("  - → decrease target by 10 deg (POSITION mode)");
  SerialUSB.println("  n → stop motor (NONE mode)");
  SerialUSB.println("  1 → AUTO_RANDOM mode (random targets 0-360 deg, 60s)");
  SerialUSB.println("  2 → AUTO_INCREMENT mode (0->360 deg, 10 deg/step, 1s each)");
  SerialUSB.println("  3 → AUTO_SPEED mode (random ±PWM, 4s/step, 60s total)");
  SerialUSB.println("  s → SPEED mode (random PWM, manual)");
  SerialUSB.println("  z → Zero ENC1 & ENC2  (NONE mode only)");
  SerialUSB.println("  r → Reset safety flag  (NONE mode only)");
  SerialUSB.println("  b → Heartbeat (dashboard keepalive)");
  SerialUSB.println("  v → Version / status info");
  SerialUSB.println("  h → Print this help + CSV header");
  SerialUSB.println("Encoders: ENC1=Maxon | ENC2=MagDisc | AS5600=AbsoluteI2C");
  SerialUSB.println("Stream: 100 Hz CSV — PKT,TIME,MODE,AUTO,ENC1,ENC2,AS5600,TGT,DES,PWM,ERR,OMEGA,SPEED_CMD");
  SerialUSB.println("===================================================");
  SerialUSB.println();
}
