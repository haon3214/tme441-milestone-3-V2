/**
 * TME 441 - Milestone 3: Object manipulation
 *
 * Tests the ultrasonic sensor, stepper motor, servo motor, and drive motors
 * while autonomously approaching and lifting a block.
 *
 * @author Noah Humphrey, Sarah Lord, Nick French
 * @version 2026
 */
#include <Stepper.h>
#include <Servo.h>
#include <Encoder.h>
#include "motor_control.h"

// Servo angles: larger values lower the lift and smaller values raise it.
const int restAngle = 125;
const int liftAngle = 35;

// Stepper rotations used to open and close the jaws.
const float rotations = 2.35;

// Set by the limit-switch interrupt while the stepper is homing.
volatile bool swPressed = false;

// The stepper has 2048 steps per revolution.
Stepper stm(2048, 22, 26, 24, 28);

// Servo motors for the lifting mechanism.
Servo svm;
Servo svm2;

/**
 * Run the object pickup and drop-off sequence once.
 */
int main(){
init();
initMotors();
Serial.begin(115200);  // Start serial output for debugging.
delay(2000);
svm.attach(52, 500, 2500);
//svm2.attach(53, 500, 2500);

  // Complete the block pickup and drop-off sequence.
  driveFunction();
  servoLift(restAngle);
  stepperMove(-rotations);
  delay(500);
  servoLift(liftAngle);
  delay(500);
  driveDistance(20);
  stepperMove(rotations);
  servoLift(restAngle);

}

/**
 * Measure the distance to the block and drive to it.
 */
void driveFunction() {
  Serial.println("Measuring distance");

  float distance = rangeToFind();

  Serial.println(distance);

  driveDistance(distance);

  Serial.println("Drive complete");

  delay(1000);
}
/**
 * Rotate the jaw stepper.
 *
 * Negative values close the jaws and positive values open them.
 * @param rotations Number of complete revolutions to move.
 */
void stepperMove(float rotations) {
  int steps = round(rotations * 2048);

  stm.setSpeed(16);
  stm.step(steps);

  delay(1000);
}
/**
 * Move the lifting servo gradually to the requested angle.
 * @param targetAngle Desired servo angle.
 */
void servoLift(int targetAngle) {
  int currentAngle = svm.read();

  while (currentAngle != targetAngle) {
    if (currentAngle < targetAngle) {
      currentAngle++;
    } else {
      currentAngle--;
    }

    svm.write(currentAngle);
    delay(50);
  }

  delay(1000);
}

/**
 * Measure range to the target with an ultrasonic sensor.
 * @return Distance in centimeters.
 */
float rangeToFind() {
  float distances[10];

  for (int i = 0; i < 10; i++) {
    distances[i] = rangeToTarget();
    delay(50);
  }

  // Sort the measurements from smallest to largest.
  for (int i = 0; i < 10 - 1; i++) {
    for (int j = i + 1; j < 10; j++) {
      if (distances[j] < distances[i]) {
        float temp = distances[i];
        distances[i] = distances[j];
        distances[j] = temp;
      }
    }
  }

  // Exclude the minimum and maximum values, then average the remaining 8.
  float sum = 0;
  for (int i = 1; i < 9; i++) {
    sum += distances[i];
  }
  return sum / 8.0;
}

/*******************************************************************************
 * Helper functions
 *******************************************************************************/
/**
 * Home a stepper motor by rotating until the limit switch is triggered,
 * then backing off slightly to release the switch and establish a known start position.
 * 
 * @param s1 The stepper motor object to home
 * @param SWITCH_PIN The pin number connected to the limit switch
 */
void findStepperHome(Stepper s1, int SWITCH_PIN) {

  s1.setSpeed(10);  // Set speed to 10 RPM

  // Initialize the limit switch
  pinMode(SWITCH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SWITCH_PIN), toggleSwitch, FALLING);

  while (!swPressed) {
    s1.step(5);  // Rotate by a small increment
  }

  s1.step(-10);  // Reverse a small amount to unpress the switch

  // Detach the interrupt to prevent further triggering
  detachInterrupt(digitalPinToInterrupt(SWITCH_PIN));
}

/**
 * Set the limit-switch state when the interrupt fires.
 */
void toggleSwitch() {
  swPressed = true;
}

/**
 * Measure range to target with ultrasonic sensor
 * @return Range to target in centimeters
 */
float rangeToTarget() {
  const int TRIG = 47;
  const int ECHO = 45;

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Send trigger pulse
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(15);
  digitalWrite(TRIG, LOW);

  // Measure echo pulse
  long dt = pulseIn(ECHO, HIGH);

  return dt / 58;  // Estimate range to target
}