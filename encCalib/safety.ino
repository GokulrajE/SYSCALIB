/* safety.ino
 * Angle limit check using ENC1 (Maxon motor encoder).
 * Runs every loop iteration regardless of control mode.
 * Sets safetyTripped and forces NONE if limits are exceeded.
 */

void safetyCheck() {
  if (safetyTripped) return;  // already handled, wait for user reset

  // Speed mode runs continuously — angle accumulates unboundedly, limit check is meaningless.
  if (ctrlType == SPEED) return;

  bool limitHit = (theta1 < ANGLE1_MIN) || (theta1 > ANGLE1_MAX);

  if (limitHit) {
    safetyTripped = true;
    ctrlType      = NONE;
    controlPWM    = 0.0f;
    stopMotor();

    SerialUSB.print("[SAFETY] Angle limit hit! theta1=");
    SerialUSB.print(theta1, 2);
    SerialUSB.print(" deg  limits=[");
    SerialUSB.print(ANGLE1_MIN, 0);
    SerialUSB.print(", ");
    SerialUSB.print(ANGLE1_MAX, 0);
    SerialUSB.println("]");
    SerialUSB.println("[SAFETY] Motor OFF. Press 'r' to reset (NONE mode only).");
  }
}
