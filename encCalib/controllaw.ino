/* controllaw.ino
 * Motor control — POSITION and SPEED modes.
 *
 * POSITION — PD controller, direct error to target (no trajectory).
 *            Motor stops inside SETTLE_DBAND.
 * SPEED    — holds a fixed PWM for SPEED_HOLD_MS, then picks a new one.
 */

// ── Top-level dispatcher ──────────────────────────────────────

void updateControlLaw() {
  switch (ctrlType) {
    case NONE:
      stopMotor();
      controlPWM   = 0.0f;
      posErr       = 0.0f;
      prevErr      = 0.0f;
      desiredAngle = theta1;
      autoMode     = AUTO_NONE;
      break;

    case POSITION:
      updatePositionControl();
      break;

    case SPEED:
      updateSpeedControl();
      break;
  }
}

// ── Minimum-jerk trajectory (MARS) ───────────────────────────

float mjt(float t) {
  t = t > 1.0f ? 1.0f : (t < 0.0f ? 0.0f : t);
  return 6.0f * pow(t, 5) - 15.0f * pow(t, 4) + 10.0f * pow(t, 3);
}

float getDesiredAngle() {
  float elapsed = (float)(nowMs - tgtStartMs) / (float)tgtDurationMs;
  return strtAngle + (targetAngle - strtAngle) * mjt(elapsed);
}

// ── POSITION mode ─────────────────────────────────────────────

void updatePositionControl() {
  float prevPWM = controlPWM;   // last tick's output — used for slew limiting
  desiredAngle = getDesiredAngle();
  posErr       = desiredAngle - theta1;

  // Settle check uses final target so we don't declare settled mid-trajectory
  float finalErr = targetAngle - theta1;
  if (abs(finalErr) <= SETTLE_DBAND) {
    stopMotor();
    controlPWM = 0.0f;
    if (!inDeadband) {
      inDeadband = true;
      prevErr    = posErr;
      SerialUSB.print("[SETTLED] at ");
      SerialUSB.print(theta1, 1);
      SerialUSB.println(" deg — press +/- to move target");
    }
    return;
  }

  if (inDeadband) {
    prevErr    = posErr;
    inDeadband = false;
  }

  // PD
  float dErr = (delTime > 0.0f) ? (posErr - prevErr) / delTime : 0.0f;
  prevErr    = posErr;
  float rawPWM = (PC_KP * posErr) + (PC_KD * dErr);

  // Velocity damping (MARS: dampenControlForSafety, scaled for direct PWM)
  float _sign = omega1 > 0.0f ? +1.0f : -1.0f;
  float _vel  = omega1 / 5.0f;
  rawPWM -= SAFETY_DAMP_VALUE * _sign * _vel * _vel;

  rawPWM = clipPWM(rawPWM);

  // If the PD output is below the motor deadband, stop cleanly.
  // Check rawPWM here (not the slewed value) — otherwise the motor can never
  // ramp past MINPWM because the slewed value stays below it and gets zeroed.
  if (abs(rawPWM) < (float)MINPWM) {
    controlPWM = 0.0f;
    sendPWMToMotor(0.0f);
    return;
  }

  // Slew rate limit — prevents instant jump to full PWM on large errors.
  // sendPWMToMotor boosts any non-zero output to at least MINPWM (ESCON safety).
  float delta = rawPWM - prevPWM;
  if (delta >  PWM_SLEW_RATE) delta =  PWM_SLEW_RATE;
  if (delta < -PWM_SLEW_RATE) delta = -PWM_SLEW_RATE;
  controlPWM = prevPWM + delta;

  sendPWMToMotor(controlPWM);
}

// ── SPEED mode ────────────────────────────────────────────────

void updateSpeedControl() {
  // In AUTO_SPEED mode the auto-mode handler owns speed changes; skip manual hold timer.
  if (autoMode != AUTO_SPEED && (nowMs - speedStartMs) >= SPEED_HOLD_MS) {
    setRandomSpeedPWM();
  }
  controlPWM = (float)targetSpeedPWM;
  controlPWM = clipPWM(controlPWM);
  sendPWMToMotor(controlPWM);
}

// ── Control type switching ────────────────────────────────────

bool setControlType(byte type) {
  if (type != NONE && ctrlType != NONE) {
    SerialUSB.println("[CTRL] Stop motor first (press 'n')");
    return false;
  }
  ctrlType   = type;
  controlPWM = 0.0f;
  posErr     = 0.0f;
  prevErr    = 0.0f;
  inDeadband = false;
  strtAngle  = theta1;
  tgtStartMs = nowMs;
  if (type == NONE) stopMotor();
  return true;
}

// ── Motor output ──────────────────────────────────────────────
// Always clamp to [MINPWM, MAXPWM] when enabled — never send 0% duty
// while ENABLE is HIGH (ESCON faults on that).

void sendPWMToMotor(float pwm) {
  if (pwm > 0.0f) {
    digitalWrite(MOTOR_ENABLE, HIGH);
    digitalWrite(MOTOR_DIR, HIGH);
    analogWrite(MOTOR_PWM, (int)min((float)MAXPWM, max(pwm, (float)MINPWM)));
  } else if (pwm < 0.0f) {
    digitalWrite(MOTOR_ENABLE, HIGH);
    digitalWrite(MOTOR_DIR, LOW);
    analogWrite(MOTOR_PWM, (int)min((float)MAXPWM, max(-pwm, (float)MINPWM)));
  } else {
    stopMotor();
  }
}

void stopMotor() {
  digitalWrite(MOTOR_ENABLE, LOW);
  analogWrite(MOTOR_PWM, 0);
}

float clipPWM(float pwm) {
  return constrain(pwm, (float)-MAXPWM, (float)MAXPWM);
}
