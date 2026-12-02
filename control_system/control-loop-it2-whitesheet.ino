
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

// ToF SDA = A4
// ToF SCL = A5
// No limit switch connections

// ========================================
// 2. MOTOR PARAMETERS
// ========================================

const int NEUTRAL = 1500;
const float TICKS_PER_REV = 696.55;
const int MOTOR_POLARITY = 1;

// Diagnostic test: motor output disabled
const bool ENABLE_MOTOR_OUTPUT = false;

// ========================================
// 3. POSITION PARAMETERS
// ========================================

const float CENTER_DISTANCE_MM = 250.0;
const float CENTER_TOLERANCE_MM = 20.0;

const float MIN_DISTANCE_MM = 10.0;
const float MAX_DISTANCE_MM = 525.0;

const int SENSOR_DIRECTION = 1;
const int ANGLE_DIRECTION = 1;

// ========================================
// 4. PD CONTROLLER GAINS
// ========================================

// Outer loop: ToF position
float Kp_ball = 20.0;
float Kd_ball = 5.0;

// Inner loop: encoder angle
float Kp_theta = 15.0;
float Kd_theta = 0.5;

// ========================================
// 5. DEADBAND COMPENSATION
// ========================================

const float FORWARD_DEADBAND = 0.0;
const float REVERSE_DEADBAND = 0.0;

// ========================================
// 6. CONTROL LIMITS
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
// 7. SYSTEM VARIABLES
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

int rangeStatus = -1;
int faultCode = 0;
int validSamples = 0;

bool sensorReady = false;
bool sensorValid = false;
bool firstReading = true;

bool armed = false;
bool started = false;
bool fault = false;
bool ballCentered = false;

unsigned long lastSensor = 0;
unsigned long lastUpdate = 0;
unsigned long lastPrint = 0;
unsigned long lastMovement = 0;
unsigned long startupTime = 0;
unsigned long testStart = 0;

// ========================================
// 8. ENCODER FUNCTIONS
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
// 9. MOTOR SAFETY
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
// 10. TOF SENSOR FEEDBACK
// ========================================

void updateToF() {

  if (!sensorReady) return;

  if (!lox.isRangeComplete()) return;

  unsigned long now = millis();

  uint16_t rawDistance =
      lox.readRangeResult();

  rangeStatus =
      lox.readRangeStatus();

  distanceMM = rawDistance;

  // TEMPORARY WHITE SHEET TEST:
  // Accept Status 0 and Status 2.
  // Status 2 is for diagnostics only.

  if ((rangeStatus != 0 &&
       rangeStatus != 2) ||
       rawDistance == 0 ||
       rawDistance == 65535 ||
       rawDistance < MIN_DISTANCE_MM ||
       rawDistance > MAX_DISTANCE_MM) {

    sensorValid = false;
    firstReading = true;
    validSamples = 0;

    if (armed) {
      triggerFault(1);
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

    // Distance filtering
    filteredDistanceMM =
        0.7 * filteredDistanceMM +
        0.3 * distanceMM;

    // Position relative to center
    ballPosition =
        SENSOR_DIRECTION *
        (filteredDistanceMM -
         CENTER_DISTANCE_MM) / 1000.0;

    // Position velocity estimation
    float rawVelocity =
        (ballPosition -
         previousBallPosition) / dt;

    // Velocity filtering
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
// 11. SETUP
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

  if (!lox.begin()) {

    triggerFault(2);

  } else if (!lox.startRangeContinuous(
              SENSOR_INTERVAL)) {

    triggerFault(3);

  } else {

    sensorReady = true;
  }

  // Beam must be horizontal at startup.

  resetEncoder();

  theta = 0;
  thetaPrevious = 0;
  previousCount = 0;

  startupTime = millis();
  lastUpdate = millis();
  lastMovement = millis();

  Serial.println(F("WHITE SHEET PD TEST"));
}

// ========================================
// 12. MAIN LOOP
// ========================================

void loop() {

  // Optional stop command
  if (Serial.available()) {

    char cmd = Serial.read();

    if (cmd == 's') {

      armed = false;
      started = true;
      stopMotor();
    }
  }

  // Read ToF feedback
  updateToF();

  unsigned long now = millis();

  // ======================================
  // AUTOMATIC INITIALIZATION
  // ======================================

  if (!started &&
      !fault &&
      sensorValid &&
      validSamples >= 10 &&
      now - startupTime >= STARTUP_DELAY &&
      now - lastSensor <= SENSOR_TIMEOUT) {

    started = true;

    // Weak-signal diagnostic readings
    // must not enable powered operation.
    armed = ENABLE_MOTOR_OUTPUT &&
            rangeStatus == 0;

    testStart = now;
    lastMovement = now;
  }

  // Sensor failure protection
  if (armed &&
      (!sensorValid ||
       rangeStatus != 0 ||
       now - lastSensor > SENSOR_TIMEOUT)) {

    triggerFault(4);
  }

  // ======================================
  // CONTROL LOOP
  // ======================================

  if (now - lastUpdate >= CONTROL_INTERVAL) {

    float dt =
        (now - lastUpdate) / 1000.0;

    lastUpdate = now;

    long count = readEncoder();

    // Encoder angle
    theta =
        count * 360.0 / TICKS_PER_REV;

    // Angular velocity
    float rawThetaVelocity =
        (theta - thetaPrevious) / dt;

    thetaVelocity =
        0.8 * thetaVelocity +
        0.2 * rawThetaVelocity;

    thetaPrevious = theta;

    if (count != previousCount) {

      lastMovement = now;
      previousCount = count;
    }

    // Angular travel protection
    if (!fault &&
        abs(theta) > MAX_TRAVEL_ANGLE) {

      triggerFault(5);
    }

    // ====================================
    // OUTER PD: POSITION CONTROL
    // ====================================

    if (sensorValid &&
        now - lastSensor <= SENSOR_TIMEOUT) {

      ballError = -ballPosition;

      ballCentered =
          abs(ballError * 1000.0)
          <= CENTER_TOLERANCE_MM;

      if (ballCentered &&
          abs(ballVelocity) < 0.02) {

        thetaDesired = 0;

      } else {

        thetaDesired =
            ANGLE_DIRECTION *
            (Kp_ball * ballError -
             Kd_ball * ballVelocity);
      }

    } else {

      thetaDesired = 0;
      ballCentered = false;
    }

    thetaDesired = constrain(
        thetaDesired,
        -MAX_TARGET_ANGLE,
         MAX_TARGET_ANGLE
    );

    // ====================================
    // INNER PD: ANGLE CONTROL
    // ====================================

    angleError =
        thetaDesired - theta;

    controlOutput =
        Kp_theta * angleError -
        Kd_theta * thetaVelocity;

    // Angle tolerance
    if (abs(angleError) <= ANGLE_TOLERANCE &&
        abs(thetaVelocity) < 1.0) {

      controlOutput = 0;

    } else {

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

    // PWM saturation
    controlOutput = constrain(
        controlOutput,
        -MAX_PWM_OUTPUT,
         MAX_PWM_OUTPUT
    );

    proposedPWM =
        NEUTRAL +
        MOTOR_POLARITY *
        (int)controlOutput;

    // ====================================
    // MOTOR OUTPUT
    // ====================================

    if (armed &&
        !fault &&
        sensorValid &&
        rangeStatus == 0 &&
        ENABLE_MOTOR_OUTPUT) {

      if (now - testStart >= TEST_TIMEOUT) {

        armed = false;
        stopMotor();

      } else if (
          abs(controlOutput) >= 20 &&
          now - lastMovement >= STALL_TIMEOUT) {

        triggerFault(6);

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
  // 13. SERIAL MONITOR OUTPUT
  // ======================================

  if (now - lastPrint >= 200) {

    lastPrint = now;

    Serial.print(F("Distance:"));
    Serial.print(distanceMM, 1);

    Serial.print(F(" | Filtered:"));
    Serial.print(filteredDistanceMM, 1);

    Serial.print(F(" | Status:"));
    Serial.print(rangeStatus);

    Serial.print(F(" | Target:"));
    Serial.print(thetaDesired, 2);

    Serial.print(F(" | Angle:"));
    Serial.print(theta, 2);

    Serial.print(F(" | PWM:"));
    Serial.print(proposedPWM);

    Serial.print(F(" | ActualPWM:"));
    Serial.print(commandedPWM);

    Serial.print(F(" | Valid:"));
    Serial.print(sensorValid ? 1 : 0);

    Serial.print(F(" | Fault:"));
    Serial.println(faultCode);
  }
}
