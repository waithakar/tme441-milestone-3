/* Motor Control Library
*  Utilities for configuring and controlling DC motors.
*
*  @author Matthew Ford
*  @version 2024.1
*
*  Feedforward added by AA Team 2 (Milestone 1 extra labor, Option 2).
*
*  This is the polled version: updatePID() does the math itself once every
*  PID_INT ms, so call it in a fast loop. Milestone 3 must use this version,
*  not the Timer5 interrupt version from November: on the Mega the Servo
*  library also runs on Timer5, and the two cannot share it.
*/

// Motor pins
#define RMOTOR 0
#define RMOTOR_DIR_A 12
#define RMOTOR_DIR_B 11
#define RMOTOR_SPD 10

#define LMOTOR 1
#define LMOTOR_DIR_A 7
#define LMOTOR_DIR_B 8
#define LMOTOR_SPD 9

// PID timing
#define PID_INT 20       // [ms] PID update interval
#define PID_REP_INT 50   // [ms] log interval

// Feedback gains, plain PID (Milestone 1 tuning)
const float K_P = 0.16;
const float K_I = 0.0013;
const float K_D = 0.0;

/* Feedforward model:  pwm_ff = K_S + K_V * |desired speed|  (sign follows direction)
*  Fitted from characterization run 2 (Oct 29, on the floor, 40 readings):
*  left R^2 = 0.974, right R^2 = 0.969. */
const float K_S_L = 58.6;      // [PWM] left wheel offset (deadband)
const float K_V_L = 0.0820;    // [PWM per tick/s] left wheel slope
const float K_S_R = 54.7;      // [PWM] right wheel offset
const float K_V_R = 0.0859;    // [PWM per tick/s] right wheel slope
const long FF_DEADZONE = 20;   // [ticks/s] smaller desired speeds get no feedforward

// Feedback gains with feedforward on: the model supplies most of the PWM, so feedback is gentler
const float K_P_FF = 0.15;
const float K_I_FF = 0.0004;   // chosen in Test 5 (0.0002 vs 0.0004)
const float K_D_FF = 0.0;

bool USE_FEEDFORWARD = true;   // false = plain PID, for comparison tests
bool USE_FEEDBACK = true;      // false = feedforward only, to check the model by itself

// Controller memory (resetPID() clears it)
unsigned long last_pid_time = 0;
unsigned long last_pid_rep_time = 0;
long last_enc_l = 0;
long last_enc_r = 0;
long err_int_l = 0;
long err_int_r = 0;
long last_speed_l = 0;
long last_speed_r = 0;

// Pin order chosen so both encoders count up when the robot drives forward
Encoder enc_r(3, 20);
Encoder enc_l(21, 2);


/* Turn a motor on at a PWM command.
*
*  @param motor  LMOTOR or RMOTOR
*  @param speed  -255 to 255, negative = backwards
*/
void motorOn(int motor, int speed) {
  if (motor == LMOTOR) {
    digitalWrite(LMOTOR_DIR_A, (speed > 0));
    digitalWrite(LMOTOR_DIR_B, !(speed > 0));
    analogWrite(LMOTOR_SPD, abs(speed));
  } else if (motor == RMOTOR) {
    digitalWrite(RMOTOR_DIR_A, (speed > 0));
    digitalWrite(RMOTOR_DIR_B, !(speed > 0));
    analogWrite(RMOTOR_SPD, abs(speed));
  }
}


/* Stop a motor fast (electronic braking).
*
*  @param motor  LMOTOR or RMOTOR
*/
void motorHalt(int motor) {
  if (motor == LMOTOR) {
    digitalWrite(LMOTOR_DIR_A, LOW);
    digitalWrite(LMOTOR_DIR_B, LOW);
    digitalWrite(LMOTOR_SPD, HIGH);
  } else if (motor == RMOTOR) {
    digitalWrite(RMOTOR_DIR_A, LOW);
    digitalWrite(RMOTOR_DIR_B, LOW);
    digitalWrite(RMOTOR_SPD, HIGH);
  }
}


void initMotors() {
  pinMode(LMOTOR_DIR_A, OUTPUT);
  pinMode(LMOTOR_DIR_B, OUTPUT);
  pinMode(LMOTOR_SPD, OUTPUT);
  pinMode(RMOTOR_DIR_A, OUTPUT);
  pinMode(RMOTOR_DIR_B, OUTPUT);
  pinMode(RMOTOR_SPD, OUTPUT);
}


/* Feedforward: turn a desired speed into a PWM guess from the motor model.
*
*  @param speed  desired speed [ticks/s], negative = backwards
*  @param k_s    offset for this wheel [PWM]
*  @param k_v    slope for this wheel [PWM per tick/s]
*  @return PWM guess with the sign of the desired speed
*/
int feedForward(long speed, float k_s, float k_v) {
  if (!USE_FEEDFORWARD) {
    return 0;
  }
  if (speed > -FF_DEADZONE && speed < FF_DEADZONE) {
    return 0;
  }
  float pwm = k_s + k_v * fabs((float)speed);
  if (speed < 0) {
    pwm = -pwm;
  }
  return (int)pwm;
}


/* Log one line for the Serial Plotter: desired and measured speeds, the
*  feedforward and integral parts of the left command, and both commands. */
void printPIDReport(long speed_l, long speed_meas_l, long speed_meas_r, int u_FF_l, int u_I_l, int u_l, int u_r) {
  Serial.print("time:");
  Serial.print(millis());
  Serial.print(", v_des_l:");
  Serial.print(speed_l);
  Serial.print(", v_meas_l:");
  Serial.print(speed_meas_l);
  Serial.print(", v_meas_r:");
  Serial.print(speed_meas_r);
  Serial.print(", ff_l:");
  Serial.print(u_FF_l);
  Serial.print(", i_l:");
  Serial.print(u_I_l);
  Serial.print(", voltage_l:");
  Serial.print(u_l);
  Serial.print(", voltage_r:");
  Serial.println(u_r);
}


/* Update the motor commands with feedforward plus feedback. Call it in a
*  fast loop; it only acts once every PID_INT ms.
*
*  @param speed_l  desired left speed [ticks/s]
*  @param speed_r  desired right speed [ticks/s]
*  @param report   print the log every PID_REP_INT ms
*/
void updatePID(long speed_l, long speed_r, bool report) {
  unsigned long curr_time = millis();
  long dt = curr_time - last_pid_time;
  if (dt < PID_INT) {
    return;
  }
  long curr_enc_l = enc_l.read();
  long curr_enc_r = enc_r.read();
  long speed_meas_l = (1000 * (curr_enc_l - last_enc_l)) / dt;
  long speed_meas_r = (1000 * (curr_enc_r - last_enc_r)) / dt;

  long err_l = speed_l - speed_meas_l;
  long err_r = speed_r - speed_meas_r;
  err_int_l += err_l * dt;
  err_int_r += err_r * dt;

  float kp = USE_FEEDFORWARD ? K_P_FF : K_P;
  float ki = USE_FEEDFORWARD ? K_I_FF : K_I;
  float kd = USE_FEEDFORWARD ? K_D_FF : K_D;
  int u_P_l = kp * err_l;
  int u_P_r = kp * err_r;
  int u_I_l = ki * err_int_l;
  int u_I_r = ki * err_int_r;
  int u_D_l = kd * (float)(speed_meas_l - last_speed_l) / dt;
  int u_D_r = kd * (float)(speed_meas_r - last_speed_r) / dt;
  if (!USE_FEEDBACK) {
    u_P_l = 0; u_I_l = 0; u_D_l = 0;
    u_P_r = 0; u_I_r = 0; u_D_r = 0;
  }

  int u_FF_l = feedForward(speed_l, K_S_L, K_V_L);
  int u_FF_r = feedForward(speed_r, K_S_R, K_V_R);
  int u_l = constrain(u_FF_l + u_P_l + u_I_l + u_D_l, -255, 255);
  int u_r = constrain(u_FF_r + u_P_r + u_I_r + u_D_r, -255, 255);
  motorOn(LMOTOR, u_l);
  motorOn(RMOTOR, u_r);

  last_enc_l = curr_enc_l;
  last_enc_r = curr_enc_r;
  last_pid_time = curr_time;
  last_speed_l = speed_meas_l;
  last_speed_r = speed_meas_r;

  if (report && curr_time - last_pid_rep_time >= PID_REP_INT) {
    printPIDReport(speed_l, speed_meas_l, speed_meas_r, u_FF_l, u_I_l, u_l, u_r);
    last_pid_rep_time = curr_time;
  }
}


/* Clear the controller memory before a new move, so an old integral or a
*  long gap since the last update cannot kick the wheels. */
void resetPID() {
  last_pid_time = millis();
  last_enc_l = enc_l.read();
  last_enc_r = enc_r.read();
  err_int_l = 0;
  err_int_r = 0;
  last_speed_l = 0;
  last_speed_r = 0;
}
