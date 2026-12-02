
#include <Servo.h>

// ================================
// HARDWARE CONFIGURATION
// ================================
const int ESC_PIN = 9;
const int ENC_A = 2;
const int ENC_B = 3;
const int LIMIT_LEFT = 4;
const int LIMIT_RIGHT = 5;

const int NEUTRAL = 1500;
const float TICKS_PER_REV = 696.55;

// ================================
// PHYSICAL PARAMETERS (SI units)
// ================================
const float BEAM_LENGTH = 0.524;
const float HALF_LENGTH = 0.262;
const float GRAVITY = 9.81;

// Current 1-inch stainless steel ball
const float BALL_MASS = 0.06864;

// For final half-inch ball, use:
// const float BALL_MASS = 0.00858;

// ================================
// INNER LOOP PD GAINS
// ================================
float Kp_theta = 15.0;
float Kd_theta = 0.5;

// ================================
// OUTER LOOP PD GAINS
// ================================
float Kp_ball = 20.0;
float Kd_ball = 5.0;

// Gravity compensation gain
// Requires experimental identification
const float Kff = 0.0;

// Safety limits
const float MAX_ANGLE = 5.0;
const float MAX_PWM = 100.0;

// Encoder variables
volatile long encoderCount = 0;
long zeroOffset = 0;

// Beam states
float theta = 0;
float thetaPrevious = 0;
float thetaVelocity = 0;
float thetaDesired = 0;

// Simulated ball states
float ballPosition = 0;
float ballDesired = 0;
float ballVelocity = 0;

// Controller variables
float ballError = 0;
float angleError = 0;
float pdOutput = 0;
float gravityTorque = 0;

bool calibrated = false;
bool fault = false;

unsigned long lastUpdate = 0;
unsigned long lastPrint = 0;

Servo esc;

// ================================
// ENCODER FUNCTIONS
// ================================
void encoderISR() {
  if (digitalRead(ENC_B) == HIGH)
    encoderCount++;
  else
    encoderCount--;
}

long readEncoder() {
  noInterrupts();
  long count = encoderCount;
  interrupts();
  return count;
}

// ================================
// SETUP
// ================================
void setup() {

  Serial.begin(115200);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(LIMIT_LEFT, INPUT_PULLUP);
  pinMode(LIMIT_RIGHT, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    encoderISR, RISING
  );

  esc.attach(ESC_PIN);
  esc.writeMicroseconds(NEUTRAL);

  Serial.println(F("Cascaded PD - DRY RUN"));
  Serial.println(F("z: Calibrate horizontal"));
  Serial.println(F("l: Ball 15 cm left"));
  Serial.println(F("r: Ball 15 cm right"));
  Serial.println(F("c: Ball at center"));
  Serial.println(F("v: Ball moving right"));
  Serial.println(F("b: Ball moving left"));
  Serial.println(F("s: Disable controller"));

  lastUpdate = millis();
}

// ================================
// MAIN CONTROL LOOP
// ================================
void loop() {

  // DRY RUN: Keep actual motor neutral
  esc.writeMicroseconds(NEUTRAL);

  // Latched limit-switch fault
  if (digitalRead(LIMIT_LEFT) == HIGH ||
      digitalRead(LIMIT_RIGHT) == HIGH) {
    fault = true;
  }

  // Serial commands
  if (Serial.available()) {

    char cmd = Serial.read();

    // Horizontal calibration
    if (cmd == 'z' && !fault) {

      zeroOffset = readEncoder();

      theta = 0;
      thetaPrevious = 0;
      thetaVelocity = 0;

      ballPosition = 0;
      ballVelocity = 0;

      calibrated = true;

      Serial.println(F("Calibrated"));
    }

    // Ball on left
    if (cmd == 'l') {
      ballPosition = -0.15;
      ballVelocity = 0;
    }

    // Ball on right
    if (cmd == 'r') {
      ballPosition = 0.15;
      ballVelocity = 0;
    }

    // Ball at center
    if (cmd == 'c') {
      ballPosition = 0;
      ballVelocity = 0;
    }

    // Simulated ball velocity
    if (cmd == 'v') ballVelocity = 0.10;
    if (cmd == 'b') ballVelocity = -0.10;

    // Disable controller
    if (cmd == 's') calibrated = false;
  }

  unsigned long now = millis();

  if (now - lastUpdate >= 20) {

    float dt = (now - lastUpdate) / 1000.0;
    lastUpdate = now;

    // Encoder-to-angle conversion
    theta = (readEncoder() - zeroOffset)
            * 360.0 / TICKS_PER_REV;

    // Angular velocity estimation
    float rawVelocity =
      (theta - thetaPrevious) / dt;

    // Low-pass filter
    thetaVelocity =
      0.8 * thetaVelocity +
      0.2 * rawVelocity;

    thetaPrevious = theta;

    // ================================
    // OUTER LOOP: BALL POSITION PD
    // ================================

    ballError = ballDesired - ballPosition;

    thetaDesired =
      Kp_ball * ballError
      - Kd_ball * ballVelocity;

    thetaDesired = constrain(
      thetaDesired, -MAX_ANGLE, MAX_ANGLE
    );

    // ================================
    // INNER LOOP: BEAM ANGLE PD
    // ================================

    angleError = thetaDesired - theta;

    pdOutput =
      Kp_theta * angleError
      - Kd_theta * thetaVelocity;

    // ================================
    // GRAVITY TORQUE ESTIMATION
    // ================================

    gravityTorque =
      BALL_MASS * GRAVITY * ballPosition
      * cos(theta * PI / 180.0);

    float gravityPWM = -Kff * gravityTorque;

    // Combined controller output
    float output = pdOutput + gravityPWM;

    output = constrain(
      output, -MAX_PWM, MAX_PWM
    );

    // Safety override
    if (!calibrated || fault) {
      output = 0;
    }

    int proposedPWM = NEUTRAL + (int)output;

    // ================================
    // SERIAL TELEMETRY
    // ================================

    if (now - lastPrint >= 250) {

      lastPrint = now;

      Serial.print(F("Ball(cm):"));
      Serial.print(ballPosition * 100, 1);

      Serial.print(F(" | Target(deg):"));
      Serial.print(thetaDesired, 2);

      Serial.print(F(" | Actual(deg):"));
      Serial.print(theta, 2);

      Serial.print(F(" | Torque(Nm):"));
      Serial.print(gravityTorque, 5);

      Serial.print(F(" | Proposed PWM:"));
      Serial.print(proposedPWM);

      Serial.print(F(" | Fault:"));
      Serial.println(fault ? "YES" : "NO");
    }
  }
}
