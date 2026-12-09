/* driving.ino
*  Everything that moves: the wheels (calibrated in Milestone 1), the lift
*  stepper and the jaw servo. Every motion loop calls checkStop(), so x over
*  Bluetooth stops it.
*
*  @team AA Team 2
*/

const float COUNTS_PER_REV = 1632.7;                              // encoder counts per wheel turn
const float WHEEL_D_CM = 8.0;
const float COUNTS_PER_CM = COUNTS_PER_REV / (PI * WHEEL_D_CM);
const int SETTLE_MS = 250;                                        // [ms] let the robot come to rest after a move

const int LIFT_STEPS_PER_REV = 2048;                              // full steps per output turn (starter)
const float SPOOL_RADIUS_MM = 8.0;                                // radius the strings wind on (CAD)
const float LIFT_STEPS_PER_MM = LIFT_STEPS_PER_REV / (2 * PI * SPOOL_RADIUS_MM);   // 40.7

const int SERVO_MIN_US = 500;          // starter: pulse widths for 0 and 180 deg
const int SERVO_MAX_US = 2500;
const int JAW_MS_PER_DEG = 12;         // [ms] slow sweep: the ledges slide in gently

Stepper lift_motor(LIFT_STEPS_PER_REV, LIFT_PINS[0], LIFT_PINS[1], LIFT_PINS[2], LIFT_PINS[3]);
Servo jaw_servo;
long lift_steps = 0;        // carriage position, steps above the floor once zeroed
bool lift_zeroed = false;   // true once z has marked the floor
int jaw_deg = JAW_OPEN;     // last angle sent to the servo


const float RAMP_ACCEL = 3000.0;   // [ticks/s per s] speed ramp: 0 to 1500 in 0.5 s
const float RAMP_START = 200.0;    // [ticks/s] first target, above the feedforward deadzone


/* Drive straight, ramping the speed up so the start does not jerk. A step
*  from 0 to full speed made the first PID update ask for 406 PWM (clipped
*  to 255), so the robot lurched.
*
*  @param distance_cm  distance [cm], positive forward
*  @param speed        cruise wheel speed [ticks/s], positive
*/
void driveDistance(float distance_cm, float speed) {
  long target_counts = (long)(fabs(distance_cm) * COUNTS_PER_CM);
  float direction = (distance_cm < 0) ? -1.0 : 1.0;
  long start_sum = enc_l.read() + enc_r.read();   // both wheels turn the same way, so the sum grows
  resetPID();
  unsigned long start_ms = millis();
  while (abs((enc_l.read() + enc_r.read()) - start_sum) / 2 < target_counts) {
    float ramp_speed = RAMP_START + RAMP_ACCEL * (millis() - start_ms) / 1000.0;
    float now_speed = direction * min(speed, ramp_speed);
    updatePID(now_speed, now_speed, LOG_WHEELS);
    checkStop();
  }
  updatePID(0, 0, LOG_WHEELS);
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  delay(SETTLE_MS);
}


void initLift() {
  lift_motor.setSpeed(LIFT_RPM);
}


/* Mark the floor: the ledges rest on it now. With no limit switch this is
*  the lift's only reference, so send z after every power on, and again if
*  the heights drift (a stepper never notices the steps it misses). */
void zeroLift() {
  lift_steps = 0;
  lift_zeroed = true;
  releaseLift();
}


/* Check that z has marked the floor, and say how to do it if not.
*
*  @return true if the lift has a zero
*/
bool liftZeroed() {
  if (!lift_zeroed) {
    Serial.println(F("LIFT not zeroed: lower the ledges onto the floor with h and a negative number, then send z"));
  }
  return lift_zeroed;
}


/* Move the carriage from where it is now. Before z there are no limits,
*  so you can bring it down to the floor; after z it stops at FLOOR_MM and
*  TOP_MM.
*
*  @param distance_mm  [mm], positive up, negative down
*/
void moveLiftBy(float distance_mm) {
  float target_mm = liftHeightMm() + distance_mm;
  if (lift_zeroed) {
    target_mm = constrain(target_mm, FLOOR_MM, TOP_MM);
  }
  stepLiftTo(lround(target_mm * LIFT_STEPS_PER_MM));
  holdOrReleaseLift();
}


/* Move the carriage to a height above the floor. Only used after z.
*
*  @param height_mm  ledge height [mm], clipped to FLOOR_MM to TOP_MM
*/
void moveLiftTo(float height_mm) {
  stepLiftTo(lround(constrain(height_mm, FLOOR_MM, TOP_MM) * LIFT_STEPS_PER_MM));
  holdOrReleaseLift();
}


/* Step the carriage to a step count, one step at a time.
*
*  @param target  steps above the floor
*/
void stepLiftTo(long target) {
  while (lift_steps != target) {
    int direction = (target > lift_steps) ? 1 : -1;
    lift_motor.step(direction * LIFT_UP);
    lift_steps += direction;
    checkStop();
  }
}


/* Keep the coils on to hold a raised carriage. Switch them off when the
*  ledges rest on the floor, or always if KEEP_COILS_ON is false. */
void holdOrReleaseLift() {
  if (!KEEP_COILS_ON || (lift_zeroed && lift_steps <= 0)) {
    releaseLift();
  }
}


float liftHeightMm() {
  return lift_steps / LIFT_STEPS_PER_MM;
}


/* Switch all four coils off. The Stepper library leaves two on. */
void releaseLift() {
  for (int coil = 0; coil < 4; coil++) {
    digitalWrite(LIFT_PINS[coil], LOW);
  }
}


void initJaws() {
  jaw_servo.write(JAW_OPEN);   // before attach, so the first pulse already says open
  jaw_servo.attach(JAW_SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
}


/* Sweep the jaws to an angle one degree at a time.
*
*  @param target_deg  servo angle [deg], clipped to 0 to 180
*/
void moveJawsTo(int target_deg) {
  target_deg = constrain(target_deg, 0, 180);
  while (jaw_deg != target_deg) {
    jaw_deg += (target_deg > jaw_deg) ? 1 : -1;
    jaw_servo.write(jaw_deg);
    delay(JAW_MS_PER_DEG);
  }
}


void printStatus() {
  Serial.print(F("STATUS lift mm "));
  Serial.print(liftHeightMm(), 1);
  Serial.print(lift_zeroed ? F(" (zeroed)") : F(" (not zeroed)"));
  Serial.print(F(", jaws deg "));
  Serial.print(jaw_deg);
  Serial.print(F(", range cm "));
  Serial.println(rangeCm(), 1);
}