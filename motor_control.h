/**
 * Motor Control Library
 * Utilities for configuring and controlling DC motors.
 *
 * @author Matthew Ford
 * @version 2024.1
 */

// Left and right motor direction and PWM pins.
#define RMOTOR 0
#define RMOTOR_DIR_A 11
#define RMOTOR_DIR_B 12
#define RMOTOR_SPD 10

#define LMOTOR 1
#define LMOTOR_DIR_A 7
#define LMOTOR_DIR_B 8
#define LMOTOR_SPD 9

// PID update and reporting intervals.
#define PID_INT 20       // PID update interval [ms]
#define PID_REP_INT 250  // PID report interval [ms]

/**
 * PID gains for motor control. Tune these values for each robot.
 */
const float K_P = .2;     // Proportional gain
const float K_I = 0.005;  // Integral gain
const float K_D = 0.0;    // Derivative gain (damping)

long last_enc_l = 0;  // Last encoder position [steps]
long last_enc_r = 0;
long last_pid_time = 0;  // Time of last control loop update [milliseconds]
long last_pid_rep_time = 0;
long err_int_l = 0;  // Error integrals
long err_int_r = 0;
long last_speed_l = 0;  // Previous measured speed [steps/sec]
long last_speed_r = 0;

// Wheel encoders.
Encoder enc_r(18, 19);  // Change pin numbers to match your own circuit
Encoder enc_l(2, 3);

/**
 * Configure the motor direction and PWM pins.
 */
void initMotors() {
  pinMode(LMOTOR_DIR_A, OUTPUT);
  pinMode(LMOTOR_DIR_B, OUTPUT);
  pinMode(LMOTOR_SPD, OUTPUT);

  pinMode(RMOTOR_DIR_A, OUTPUT);
  pinMode(RMOTOR_DIR_B, OUTPUT);
  pinMode(RMOTOR_SPD, OUTPUT);
}

/**
 * Turn a motor on at the requested speed.
 *
 * @param motor Motor to control (LMOTOR or RMOTOR).
 * @param speed Requested speed from -255 to 255; negative rotates backward.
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

/**
 * Stop a motor quickly using electronic braking.
 *
 * @param motor Motor to stop (LMOTOR or RMOTOR).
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

/**
 * Update motor voltages using PID feedback control.
 *
 * Call repeatedly during motion. Adjust PID_INT to change the update interval.
 *
 * @param speed_l Desired left-motor speed [ticks/second].
 * @param speed_r Desired right-motor speed [ticks/second].
 * @param report Whether to print telemetry periodically.
 */
void updatePID(long speed_l, long speed_r, bool report) {

  long curr_time = millis();
  long dt = curr_time - last_pid_time;

  if (dt >= PID_INT) {
    // Measure the motor speeds from encoder changes.
    long curr_enc_l = enc_l.read();
    long curr_enc_r = enc_r.read();

    long speed_meas_l = (1000 * (curr_enc_l - last_enc_l)) / dt;
    long speed_meas_r = (1000 * (curr_enc_r - last_enc_r)) / dt;

    // Calculate the error between desired and measured speeds.
    long err_l = speed_l - speed_meas_l;
    long err_r = speed_r - speed_meas_r;

    // Update error integrals.
    err_int_l = err_int_l + err_l * dt;
    err_int_r = err_int_r + err_r * dt;

    // Calculate proportional, integral, and derivative control terms.
    int u_P_l = K_P * err_l;
    int u_P_r = K_P * err_r;
    int u_I_l = K_I * err_int_l;
    int u_I_r = K_I * err_int_r;
    int u_D_l = K_D * ((speed_meas_l - last_speed_l) / dt);
    int u_D_r = K_D * ((speed_meas_r - last_speed_r) / dt);

    int u_l = constrain(int(u_P_l + u_I_l + u_D_l), -255, 255);
    int u_r = constrain(int(u_P_r + u_I_r + u_D_r), -255, 255);

    // Save the encoder and speed values for the next update.
    last_enc_l = curr_enc_l;
    last_enc_r = curr_enc_r;
    last_pid_time = curr_time;
    last_speed_l = speed_meas_l;
    last_speed_r = speed_meas_r;

    // Apply the calculated PID outputs to both motors.
    motorOn(LMOTOR, u_l);
    motorOn(RMOTOR, u_r);

    // Optional PID telemetry for serial debugging.
    if (report && (curr_time - last_pid_rep_time) > PID_REP_INT) {
      // Serial.print("time:");
      // Serial.print(curr_time);
      // Serial.print(", v_meas_l:");
      // Serial.print(speed_meas_l);
      // Serial.print(", v_meas_r:");
      // Serial.print(speed_meas_r);
      // Serial.print(", voltage_l:");
      // Serial.print(u_l);
      // Serial.print(", voltage_r:");
      // Serial.println(u_r);

      last_pid_rep_time = curr_time;
    }
  }
}

/**
 * Reset PID integrals and recorded encoder/speed state.
 */
void resetPID() {
  last_speed_l = 0;
  last_speed_r = 0;
  err_int_l = 0;
  err_int_r = 0;
  last_enc_l = enc_l.read();
  last_enc_r = enc_r.read();
  last_pid_time = millis();
}