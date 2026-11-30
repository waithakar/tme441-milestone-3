/* Motor Control Library
*  Utilities for configuring and controlling DC motors.
*
*  @author Matthew Ford
*  @version 2024.1
*
*  EXTRA LABOR, Option 2: feedforward control added by AA Team 2.
*  Lines tagged [FF] add the feedforward block. Lines tagged [REPORT]
*  only change what gets printed.
*/

// Define motor control pins
#define RMOTOR 0
#define RMOTOR_DIR_A 12
#define RMOTOR_DIR_B 11
#define RMOTOR_SPD 10

#define LMOTOR 1
#define LMOTOR_DIR_A 7
#define LMOTOR_DIR_B 8
#define LMOTOR_SPD 9

// Define PID options
#define PID_INT 20       // PID update interval [ms]
#define PID_REP_INT 250   // PID report interval [ms]  

/* Global variables for PID motor control. You will need to tune these
*  parameters for your own robot. */
const float K_P = 0.16;    // Proportional gain   (AA Team 2 milestone tuning)
const float K_I = 0.0013;  // Integral gain
const float K_D = 0.000;   // Derivative gain (damping)

/* [FF] Feedforward model (the open loop block Co in the assignment):
*
*      pwm_ff = K_S + K_V * |desired speed|      (sign follows direction)
*
*  K_S = PWM where the wheel just starts to turn (deadband offset) [PWM]
*  K_V = extra PWM needed for each tick/s of speed [PWM per (ticks/s)]
*
*  Fitted from AA Team 2 characterization run 2 (Oct 29, on the floor,
*  40 readings): left R^2 = 0.974, right R^2 = 0.969.
*  (Run 1, Oct 28: K_S_L 56.3, K_V_L 0.0889, K_S_R 54.6, K_V_R 0.0937.) */
const float K_S_L = 58.6;    // [FF] left wheel offset
const float K_V_L = 0.0820;  // [FF] left wheel slope
const float K_S_R = 54.7;    // [FF] right wheel offset
const float K_V_R = 0.0859;  // [FF] right wheel slope
const long FF_DEADZONE = 20; // [FF] desired speeds smaller than this get no feedforward [ticks/s]

/* [FF] Feedback gains used when feedforward is ON. The feedforward guess
*  already supplies most of the PWM, so feedback only fixes small leftover
*  errors and should be gentler. Without this, the old K_P pushes on top of
*  the feedforward guess and the speed overshoots. */
const float K_P_FF = 0.15;   // [FF]
const float K_I_FF = 0.0004; // [FF] chosen from Test 5 (0.0002 vs 0.0004)
const float K_D_FF = 0.0;    // [FF] matches the team's K_D = 0

bool USE_FEEDFORWARD = true; // [FF] false = plain PID, used for comparison tests
bool USE_FEEDBACK = true;    // [FF] false = feedforward only, used to check the model by itself

long last_enc_l = 0;  // Last encoder position [steps]
long last_enc_r = 0;
long last_pid_time = 0;  // Time of last control loop update [microsecs]
long last_pid_rep_time = 0;
long err_int_l = 0;  // Error integrals
long err_int_r = 0;
long last_speed_l = 0;  // Previous measured speed [steps/sec]
long last_speed_r = 0;

// Attach encoders
Encoder enc_r(3,20);   
Encoder enc_l(21,2);

// Initialize motors
void initMotors() {
  pinMode(LMOTOR_DIR_A, OUTPUT);
  pinMode(LMOTOR_DIR_B, OUTPUT);
  pinMode(LMOTOR_SPD, OUTPUT);

  pinMode(RMOTOR_DIR_A, OUTPUT);
  pinMode(RMOTOR_DIR_B, OUTPUT);
  pinMode(RMOTOR_SPD, OUTPUT);
}

/* Turn motor on at desired speed
*
*  @param motor Which motor to turn on (LMOTOR or RMOTOR).
*  @param speed Desired speed, -255 to 255. Negative = backwards.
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

/* Stop motor FAST (electronic braking)
*
*  @ param motor Which motor to turn on (LMOTOR or RMOTOR).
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

/* [FF] Open loop controller Co: turns a desired speed into a PWM guess.
*
*  @param speed Desired speed [ticks/s], negative = backwards.
*  @param k_s   Offset for this wheel [PWM].
*  @param k_v   Slope for this wheel [PWM per (ticks/s)].
*  @return PWM guess, -255 to 255 range before the final constrain.
*/
int feedForward(long speed, float k_s, float k_v) {
  if (!USE_FEEDFORWARD) {
    return 0;
  }
  if (speed > -FF_DEADZONE && speed < FF_DEADZONE) {
    return 0;   // asking for (almost) zero speed: no push
  }
  float pwm = k_s + k_v * fabs((float)speed);
  if (speed < 0) {
    pwm = -pwm;
  }
  return (int)pwm;
}

/* Update motor voltages using feedback control
*
*  This function should be called repeatedly in a fast loop to update
*  the control signals. The PID update interval can be adjusted by
*  changing the constant PID_INT.
*
*  @param speed_l Desired speed of left motor [ticks/second].
*  @param speed_r ...              right motor.
*  @param report Print data to Serial Monitor periodically.
*/
void updatePID(long speed_l, long speed_r, bool report) {

  long curr_time = millis();  // Get current clock time
  long dt = curr_time - last_pid_time;

  if (dt >= PID_INT) {
    // Calculate motor speeds
    long curr_enc_l = enc_l.read();
    long curr_enc_r = enc_r.read();

    long speed_meas_l = (1000 * (curr_enc_l - last_enc_l)) / dt;
    long speed_meas_r = (1000 * (curr_enc_r - last_enc_r)) / dt;

    // Calculate error signals
    long err_l = speed_l - speed_meas_l;
    long err_r = speed_r - speed_meas_r;

    // Update error integrals, with anti-windup correction.
    err_int_l = err_int_l + err_l * dt;
    err_int_r = err_int_r + err_r * dt;

    // [FF] Pick the gain set that matches the controller in use
    float kp = USE_FEEDFORWARD ? K_P_FF : K_P;
    float ki = USE_FEEDFORWARD ? K_I_FF : K_I;
    float kd = USE_FEEDFORWARD ? K_D_FF : K_D;

    // Calculate control signals
    int u_P_l = kp * err_l;
    int u_P_r = kp * err_r;
    int u_I_l = ki * err_int_l;
    int u_I_r = ki * err_int_r;
    int u_D_l = kd * ((speed_meas_l - last_speed_l) / dt);
    int u_D_r = kd * ((speed_meas_r - last_speed_r) / dt);

    // [FF] Switch feedback off when testing the model on its own
    if (!USE_FEEDBACK) {
      u_P_l = 0; u_I_l = 0; u_D_l = 0;
      u_P_r = 0; u_I_r = 0; u_D_r = 0;
    }

    // [FF] Feedforward guess from the motor model
    int u_FF_l = feedForward(speed_l, K_S_L, K_V_L);
    int u_FF_r = feedForward(speed_r, K_S_R, K_V_R);

    // [FF] Total command = feedforward guess + feedback correction
    int u_l = constrain(int(u_FF_l + u_P_l + u_I_l + u_D_l), -255, 255);
    int u_r = constrain(int(u_FF_r + u_P_r + u_I_r + u_D_r), -255, 255);

    // Update "memory" variables
    last_enc_l = curr_enc_l;
    last_enc_r = curr_enc_r;
    last_pid_time = curr_time;
    last_speed_l = speed_meas_l;
    last_speed_r = speed_meas_r;

    // Set motor speeds
    motorOn(LMOTOR, u_l);
    motorOn(RMOTOR, u_r);

    // Report values to Serial Monitor
    if (report && (curr_time - last_pid_rep_time) > PID_REP_INT) {
      Serial.print("time:");
      Serial.print(curr_time);
      Serial.print(", v_des_l:");     // [REPORT] desired speed, so ramps show on the plot
      Serial.print(speed_l);
      Serial.print(", v_meas_l:");
      Serial.print(speed_meas_l);
      Serial.print(", v_meas_r:");
      Serial.print(speed_meas_r);
      Serial.print(", ff_l:");        // [REPORT] feedforward part of the left command
      Serial.print(u_FF_l);
      Serial.print(", i_l:");         // [REPORT] integral part (should stay small with FF)
      Serial.print(u_I_l);
      Serial.print(", voltage_l:");
      Serial.print(u_l);
      Serial.print(", voltage_r:");
      Serial.println(u_r);

      last_pid_rep_time = curr_time;
    }
  }
}

// Reset PID "memory" terms
void resetPID() {
  last_speed_l = 0;
  last_speed_r = 0;
  err_int_l = 0;
  err_int_r = 0;
  last_enc_l = enc_l.read();
  last_enc_r = enc_r.read();
  last_pid_time = millis();
}