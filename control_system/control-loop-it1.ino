#include <Servo.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

Servo esc;
Adafruit_VL53L0X lox;

// ========================================
// 1. HARDWARE CONFIGURATION
// ========================================

const int ESC_PIN = 9;
const int ENC_A = 2;
const int ENC_B = 3;

// ToF SDA: A4
// ToF SCL: A5
// No limit switches

// ========================================
// 2. MOTOR PARAMETERS
// ========================================

const int NEUTRAL = 1500;
const float TICKS_PER_REV = 696.55;
const int MOTOR_POLARITY = 1;

// Keep disabled until physical safety
// and feedback directions are verified.
const bool ENABLE_MOTOR_OUTPUT = false;

// ========================================
// 3. BALL POSITION PARAMETERS
// ========================================

const float BEAM_LENGTH_MM = 524.0;

const float CENTER_DISTANCE_MM = 250.0;
const float CENTER_TOLERANCE_MM = 20.0;

// +1 for sensor at left end
// -1 for sensor at right end
const int SENSOR_DIRECTION = 1;

// +1 if positive encoder angle
// lowers the right end of the beam
const int ANGLE_DIRECTION = 1;

// ========================================
// 4. OUTER LOOP: BALL POSITION PD
// ========================================

float Kp_ball = 20.0;
float Kd_ball = 5.0;

// ========================================
// 5. INNER LOOP: BEAM ANGLE PD
// ========================================

float Kp_theta = 15.0;
float Kd_theta = 0.5;

// ========================================
// 6. MOTOR DEADBAND COMPENSATION
// ========================================

// Update after experimental identification
const float FORWARD_DEADBAND = 0.0;
const float REVERSE_DEADBAND = 0.0;

// ========================================
// 7. CONTROLLER LIMITS
// ========================================

const float MAX_TARGET_ANGLE = 3.0;
const float MAX_TRAVEL_ANGLE = 5.0;

const float MAX_PWM_OUTPUT = 60.0;
const float ANGLE_TOLERANCE = 0.52;

const unsigned long CONTROL_INTERVAL = 20;
const unsigned long SENSOR_INTERVAL = 50;
const unsigned long SENSOR_TIMEOUT = 200;
const unsigned long STALL_TIMEOUT = 500;
const unsigned long STARTUP_DELAY = 3000;
const unsigned long TEST_TIMEOUT = 3000;

// ========================================
// 8. SYSTEM VARIABLES
// ========================================

volatile long encoderCount = 0;
long previousCount = 0;

float theta = 0;
float thetaPrevious = 0;
float thetaVelocity = 0;
float thetaDesired = 0;

float distanceMM = 0;
float filteredDistanceMM = 250.0;

float ballPosition = 0;
float previousBallPosition = 0;
float ballVelocity = 0;
float ballError = 0;

float angleError = 0;
float controlOutput = 0;

int proposedPWM = NEUTRAL;
int commandedPWM = NEUTRAL;

bool sensorValid = false;
bool firstReading = true;

bool armed = false;
bool fault = false;
bool started = false;
bool ballCentered = false;
bool sensorReady = false;

int validSamples = 0;
int faultCode = 0;

unsigned long lastUpdate = 0;
unsigned long lastSensor = 0;
unsigned long lastPrint = 0;
unsigned long lastMovement = 0;
unsigned long startupTime = 0;
unsigned long testStart = 0;

// ========================================
// 9. ENCODER FUNCTIONS
// ========================================

void encoderISR() {

  if (digitalRead(ENC_B) == HIGH) {
    encoderCount++;
  } else {
    encoderCount--;
  }
}

long readEncoder() {

  noInterrupts();

  long count = encoderCount;

  interrupts();

  return count;
}

void resetEncoder() {

  noInterrupts();

  encoderCount = 0;

  interrupts();
}

// ========================================
// 10. MOTOR SAFETY FUNCTIONS
// ========================================

void stopMotor() {

  commandedPWM = NEUTRAL;

  esc.writeMicroseconds(NEUTRAL);
}

void triggerFault(int code) {

  fault = true;
  faultCode = code;
  armed = false;
  started = true;

  stopMotor();
}

// ========================================
// 11. TOF SENSOR FEEDBACK
// ========================================

void updateToF() {

  if (!sensorReady) {
    return;
  }

  if (!lox.isRangeComplete()) {
    return;
  }

  unsigned long now = millis();

  uint16_t rawDistance =
      lox.readRangeResult();

  uint8_t status =
      lox.readRangeStatus();

Serial.print(F("RAW DISTANCE: "));
Serial.print(rawDistance);

Serial.print(F(" | RANGE STATUS: "));
Serial.println(status);

  // Reject unreliable measurements
  if (status != 0 ||
      rawDistance == 0 ||
      rawDistance == 65535) {

    sensorValid = false;
    validSamples = 0;
    firstReading = true;

    if (armed) {
      triggerFault(1);
    }

    return;
  }

  distanceMM = rawDistance;

  // Check approximate physical travel bounds
  if (abs(distanceMM - CENTER_DISTANCE_MM)
      > BEAM_LENGTH_MM / 2.0) {

    sensorValid = false;
    validSamples = 0;
    firstReading = true;

    if (armed) {
      triggerFault(2);
    }

    return;
  }

  float dt =
      (now - lastSensor) / 1000.0;

  if (firstReading || dt <= 0) {

    filteredDistanceMM = distanceMM;

    ballPosition =
        SENSOR_DIRECTION *
        (filteredDistanceMM -
         CENTER_DISTANCE_MM) / 1000.0;

    previousBallPosition = ballPosition;

    ballVelocity = 0;

    firstReading = false;

  } else {

    // Low-pass filter for ToF noise
    filteredDistanceMM =
        0.7 * filteredDistanceMM +
        0.3 * distanceMM;

    // Convert millimeters to meters
    ballPosition =
        SENSOR_DIRECTION *
        (filteredDistanceMM -
         CENTER_DISTANCE_MM) / 1000.0;

    // Estimate ball velocity
    float rawVelocity =
        (ballPosition -
         previousBallPosition) / dt;

    // Low-pass filter for velocity
    ballVelocity =
        0.8 * ballVelocity +
        0.2 * rawVelocity;
  }

  previousBallPosition = ballPosition;

  lastSensor = now;

  sensorValid = true;

  if (validSamples < 10) {
    validSamples++;
  }
}

// ========================================
// 12. AUTOMATIC INITIALIZATION
// ========================================

void setup() {

  Serial.begin(115200);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    encoderISR,
    RISING
  );

  esc.attach(ESC_PIN);

  stopMotor();

  Wire.begin();

  #if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(5000, true);
  #endif

  // Initialize ToF sensor
  if (!lox.begin()) {

    triggerFault(3);

  } else if (!lox.startRangeContinuous(
             SENSOR_INTERVAL)) {

    triggerFault(4);

  } else {

    sensorReady = true;
  }

  // IMPORTANT:
  // Beam must be horizontal and stationary
  // before switching on the Arduino.

  resetEncoder();

  theta = 0;
  thetaPrevious = 0;
  thetaVelocity = 0;

  previousCount = 0;

  startupTime = millis();
  lastUpdate = millis();
  lastMovement = millis();
}

// ========================================
// 13. MAIN CONTROL LOOP
// ========================================

void loop() {

  // Optional manual stop command
  if (Serial.available()) {

    char cmd = Serial.read();

    if (cmd == 's') {

      armed = false;
      started = true;

      stopMotor();
    }
  }

  // Read ToF sensor
  updateToF();

  unsigned long now = millis();

  // ======================================
  // AUTOMATIC STARTUP
  // ======================================

  if (!started &&
      !fault &&
      now - startupTime >= STARTUP_DELAY &&
      validSamples >= 10 &&
      sensorValid &&
      now - lastSensor <= SENSOR_TIMEOUT) {

    started = true;

    armed = ENABLE_MOTOR_OUTPUT;

    testStart = now;
    lastMovement = now;
  }

  // Sensor timeout protection
  if (armed &&
      (!sensorValid ||
       now - lastSensor > SENSOR_TIMEOUT)) {

    triggerFault(5);
  }

  // ======================================
  // CONTROL LOOP: NOMINAL 50 Hz
  // ======================================

  if (now - lastUpdate >= CONTROL_INTERVAL) {

    float dt =
        (now - lastUpdate) / 1000.0;

    lastUpdate = now;

    long count = readEncoder();

    // Encoder-to-angle conversion
    theta =
        count * 360.0 / TICKS_PER_REV;

    // Angular velocity estimation
    float rawThetaVelocity =
        (theta - thetaPrevious) / dt;

    thetaVelocity =
        0.8 * thetaVelocity +
        0.2 * rawThetaVelocity;

    thetaPrevious = theta;

    // Detect encoder movement
    if (count != previousCount) {

      lastMovement = now;
      previousCount = count;
    }

    // ====================================
    // ANGULAR TRAVEL PROTECTION
    // ====================================

    if (!fault &&
        abs(theta) > MAX_TRAVEL_ANGLE) {

      triggerFault(6);
    }

    // ====================================
    // OUTER LOOP: BALL POSITION PD
    // ====================================

    if (sensorValid &&
        now - lastSensor <= SENSOR_TIMEOUT) {

      // Desired ball position = zero
      // Zero corresponds to 250 mm

      ballError = -ballPosition;

      // Check whether the ball is within
      // the 230-270 mm center region

      ballCentered =
          abs(ballError * 1000.0)
          <= CENTER_TOLERANCE_MM;

      if (ballCentered &&
          abs(ballVelocity) < 0.02) {

        // Ball is near center and nearly
        // stationary: level the beam

        thetaDesired = 0.0;

      } else {

        // Cascaded outer PD control
        thetaDesired =
            ANGLE_DIRECTION *
            (Kp_ball * ballError -
             Kd_ball * ballVelocity);
      }

    } else {

      thetaDesired = 0;
      ballCentered = false;
    }

    // Limit desired beam inclination

    thetaDesired = constrain(
      thetaDesired,
      -MAX_TARGET_ANGLE,
       MAX_TARGET_ANGLE
    );

    // ====================================
    // INNER LOOP: BEAM ANGLE PD
    // ====================================

    angleError =
        thetaDesired - theta;

    controlOutput =
        Kp_theta * angleError -
        Kd_theta * thetaVelocity;

    // ====================================
    // ANGULAR POSITION TOLERANCE
    // ====================================

    if (abs(angleError) <= ANGLE_TOLERANCE &&
        abs(thetaVelocity) < 1.0) {

      controlOutput = 0;

    } else {

      // Optional deadband compensation

      if (controlOutput > 0) {

        controlOutput = max(
          controlOutput,
          FORWARD_DEADBAND
        );

      } else if (controlOutput < 0) {

        controlOutput = min(
          controlOutput,
          -REVERSE_DEADBAND
        );
      }
    }

    // ====================================
    // MOTOR OUTPUT SATURATION
    // ====================================

    controlOutput = constrain(
      controlOutput,
      -MAX_PWM_OUTPUT,
       MAX_PWM_OUTPUT
    );

    proposedPWM =
        NEUTRAL +
        MOTOR_POLARITY * (int)controlOutput;

    // ====================================
    // ACTUAL MOTOR COMMAND
    // ====================================

    if (armed &&
        sensorValid &&
        !fault &&
        ENABLE_MOTOR_OUTPUT) {

      if (now - testStart >= TEST_TIMEOUT) {

        armed = false;

        stopMotor();

      } else if (
          abs(controlOutput) >= 20 &&
          now - lastMovement >=
              STALL_TIMEOUT) {

        triggerFault(7);

      } else {

        commandedPWM = proposedPWM;

        esc.writeMicroseconds(commandedPWM);

        if (abs(controlOutput) < 20) {

          lastMovement = now;
        }
      }

    } else {

      stopMotor();
    }
  }

  // ======================================
  // 14. SERIAL PLOTTER TELEMETRY
  // ======================================

  if (now - lastPrint >= 100) {

    lastPrint = now;

    Serial.print(F("Distance:"));
    Serial.print(distanceMM);

    Serial.print(F(",Filtered:"));
    Serial.print(filteredDistanceMM);

    Serial.print(F(",Setpoint:"));
    Serial.print(CENTER_DISTANCE_MM);

    Serial.print(F(",UpperLimit:"));
    Serial.print(
      CENTER_DISTANCE_MM +
      CENTER_TOLERANCE_MM
    );

    Serial.print(F(",LowerLimit:"));
    Serial.print(
      CENTER_DISTANCE_MM -
      CENTER_TOLERANCE_MM
    );

    Serial.print(F(",TargetAngle:"));
    Serial.print(thetaDesired);

    Serial.print(F(",ActualAngle:"));
    Serial.print(theta);

    Serial.print(F(",BallVelocity:"));
    Serial.print(ballVelocity);

    Serial.print(F(",ProposedPWM:"));
    Serial.print(proposedPWM);

    Serial.print(F(",ActualPWM:"));
    Serial.print(commandedPWM);

    Serial.print(F(",Centered:"));
    Serial.print(ballCentered ? 1 : 0);

    Serial.print(F(",ToFValid:"));
    Serial.print(sensorValid ? 1 : 0);

    Serial.print(F(",Armed:"));
    Serial.print(armed ? 1 : 0);

    Serial.print(F(",Fault:"));
    Serial.println(faultCode);
  }
}