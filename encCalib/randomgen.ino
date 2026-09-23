/* randomgen.ino
 * Generates random position targets and speed PWM values.
 * Called from controllaw.ino when the motor needs a new command.
 */

// Go to a specific angle target. Starts a fresh minimum-jerk trajectory.
// Duration scales with distance (25 ms/deg) so large moves stay slow.
void setPositionTarget(float angle) {
  strtAngle   = theta1;
  targetAngle = constrain(angle, ANGLE1_MIN, ANGLE1_MAX);
  float dist  = abs(targetAngle - strtAngle);
  tgtDurationMs = max(TGT_DURATION_MS, (unsigned long)(dist * 25.0f));
  tgtStartMs  = nowMs;
  prevErr     = 0.0f;
  inDeadband  = false;

  SerialUSB.print("[POS] Target: ");
  SerialUSB.print(targetAngle, 1);
  SerialUSB.print(" deg  (from ");
  SerialUSB.print(theta1, 1);
  SerialUSB.print(" deg)  traj=");
  SerialUSB.print(tgtDurationMs);
  SerialUSB.println(" ms");
}

// Pick a new random angle target within [POS_RAND_MIN, POS_RAND_MAX].
// Starts a fresh minimum-jerk trajectory from the current position.
void setRandomPositionTarget() {
  strtAngle   = theta1;
  // random() works on integers — scale by 10 for one decimal place
  targetAngle = (float)random((long)(POS_RAND_MIN * 10),
                               (long)(POS_RAND_MAX * 10) + 1) / 10.0f;
  tgtStartMs  = nowMs;
  inDeadband  = false;

  SerialUSB.print("[POS] New target: ");
  SerialUSB.print(targetAngle, 1);
  SerialUSB.print(" deg  (from ");
  SerialUSB.print(strtAngle, 1);
  SerialUSB.println(" deg)");
}

// Pick a new random signed PWM in [SPEED_PWM_MIN, SPEED_PWM_MAX].
void setRandomSpeedPWM() {
  targetSpeedPWM = (int)random(SPEED_PWM_MIN, (long)SPEED_PWM_MAX + 1);
  speedStartMs   = nowMs;

  SerialUSB.print("[SPD] New PWM: ");
  SerialUSB.println(targetSpeedPWM);
}

// Pick a new random speed for the speed test — both directions, magnitude in [SPEED_PWM_MIN, SPEED_PWM_MAX].
void setRandomSpeedTestPWM() {
  int magnitude  = (int)random(SPEED_PWM_MIN, (long)SPEED_PWM_MAX + 1);
  targetSpeedPWM = (random(2) == 0) ? magnitude : -magnitude;
  speedStartMs   = nowMs;

  SerialUSB.print("[SPD-TEST] PWM: ");
  SerialUSB.println(targetSpeedPWM);
}
