#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

/*
  Motor Driver Pin Mapping (L298N V1.3)
  -------------------------------------
  E1 → PWM speed control for left motor  (Arduino D11)
  M1 → Direction control for left motor  (Arduino D13)
  E2 → PWM speed control for right motor (Arduino D10)
  M2 → Direction control for right motor (Arduino D12)

  These pins directly correspond to the labelled inputs on the L298N board.
*/

int E1 = 11;
int E2 = 10;
int M1 = 13;
int M2 = 12;
int Mot_speed = 255;   // Maximum PWM output for full motor speed

// Ultrasonic sensor (single-pin trigger/echo configuration)
int pingPin = 6;

// IMU object (Adafruit BNO055)
Adafruit_BNO055 bno = Adafruit_BNO055();

void setup() {
  Serial.begin(9600);

  // ---------------------------------------------------------
  // Configure motor driver pins
  // ---------------------------------------------------------
  pinMode(E1, OUTPUT);
  pinMode(E2, OUTPUT);
  pinMode(M1, OUTPUT);
  pinMode(M2, OUTPUT);

  // ---------------------------------------------------------
  // Initialise the IMU and verify communication
  // ---------------------------------------------------------
  if (!bno.begin()) {
    Serial.println("IMU not detected");
    while (1); // Halt execution if the IMU is missing
  }

  delay(1000); // Allow IMU sensors and fusion algorithm to stabilise
  bno.setExtCrystalUse(true); // Enables external crystal for improved accuracy
}

void loop() {

  // ---------------------------------------------------------
  // 1. Move forward 2 metres (time‑based calibration)
  // ---------------------------------------------------------
  moveForward(Mot_speed);
  delay(4500); // Duration determined experimentally
  stopMotors();
  delay(500);

  // ---------------------------------------------------------
  // 2. Rotate left to heading -90° using IMU feedback
  // ---------------------------------------------------------
  turnToHeading(-90);
  stopMotors();
  delay(500);

  // ---------------------------------------------------------
  // 3. Move forward 1 metre
  // ---------------------------------------------------------
  moveForward(Mot_speed);
  delay(2100);
  stopMotors();
  delay(500);

  // ---------------------------------------------------------
  // 4. Rotate right back to heading 0°
  // ---------------------------------------------------------
  turnToHeading(0);
  stopMotors();
  delay(500);

  // ---------------------------------------------------------
  // 5. Final approach: move forward until ultrasonic detects target
  // ---------------------------------------------------------
  moveForward(Mot_speed);

  while (true) {
    long cm = getDistance(); // Read distance from ultrasonic sensor
    Serial.print(cm);
    Serial.println(" cm");

    // Stop early to compensate for inertia and ensure safe stopping
    if (cm <= 7) {
      stopMotors();
      break;
    }

    delay(100); // Prevent excessive sensor polling
  }

  while (true); // End of program (halt)
}

// =============================================================
// MOTOR CONTROL FUNCTIONS
// =============================================================

void moveForward(int speed) {
  // Set both motors to forward direction
  digitalWrite(M1, HIGH);
  digitalWrite(M2, HIGH);

  // Apply PWM speed control
  analogWrite(E1, 255);
  analogWrite(E2, 255);
}

void stopMotors() {
  // Set PWM to zero to stop both motors
  analogWrite(E1, 0);
  analogWrite(E2, 0);
}

void spinLeft(int speed) {
  // Left motor forward, right motor backward → rotates left
  digitalWrite(M1, HIGH);
  digitalWrite(M2, LOW);

  analogWrite(E1, speed);
  analogWrite(E2, speed);
}

void spinRight(int speed) {
  // Left motor backward, right motor forward → rotates right
  digitalWrite(M1, LOW);
  digitalWrite(M2, HIGH);

  analogWrite(E1, speed);
  analogWrite(E2, speed);
}

// =============================================================
// IMU HEADING FUNCTIONS
// =============================================================

float getHeading() {
  // Read Euler heading angle from the IMU (0°–360°)
  float h = bno.getVector(Adafruit_BNO055::VECTOR_EULER).x();

  // Convert to -180° to +180° range for easier comparison
  return (h > 180) ? h - 360 : h;
}

void turnToHeading(float target) {
  // Rotate until the heading is within ±2° of the target
  while (abs(getHeading() - target) > 2) {

    // Determine rotation direction based on current heading
    if (getHeading() > target)
      spinLeft(Mot_speed / 1.5);  // Reduced speed for precision
    else
      spinRight(Mot_speed / 1.5);

    delay(10); // Small delay to stabilise IMU readings
  }
}

// =============================================================
// ULTRASONIC DISTANCE FUNCTIONS
// =============================================================

long getDistance() {
  long duration, cm;

  // Trigger pulse: send a short HIGH signal
  pinMode(pingPin, OUTPUT);
  digitalWrite(pingPin, LOW);
  delayMicroseconds(2);
  digitalWrite(pingPin, HIGH);
  delayMicroseconds(5);
  digitalWrite(pingPin, LOW);

  // Switch pin to input mode to read echo return time
  pinMode(pingPin, INPUT);
  duration = pulseIn(pingPin, HIGH);

  // Convert time-of-flight to distance in centimetres
  cm = microsecondsToCentimeters(duration);
  return cm;
}

long microsecondsToCentimeters(long microseconds) {
  // Standard HC‑SR04 conversion:
  // Speed of sound ≈ 29 µs/cm (round trip → divide by 2)
  return microseconds / 29 / 2;
}
