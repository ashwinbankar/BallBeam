#include <Servo.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

Servo esc;
Adafruit_VL53L0X lox;

// Hardware Pins
const int ESC_PIN = 13;
const int ENC_A = 2;
const int ENC_B = 3;
const int LIMIT_LEFT = 4;   // NC fail-safe (HIGH = HIT), negative PWM direction
const int LIMIT_RIGHT = 5;  // NC fail-safe (HIGH = HIT), positive PWM direction

// Calibration & Polarity
const int NEUTRAL = 1500;
const float TICKS_PER_REV = 696.55;
const float CENTER_DISTANCE_MM = 250.0;
const float CENTER_TOLERANCE_MM = 15.0;
const int SENSOR_DIRECTION = 1;
const int ANGLE_DIRECTION = 1;   // Flip to -1 if beam tilts the wrong way for the ball
const int MOTOR_POLARITY = 1;    // Verified in Stage 13

// Cascaded PD Gains
float Kp_ball = 20.0;
float Kd_ball = 5.0;
float Kp_theta = 15.0;
float Kd_theta = 0.5;

// Safety & Control Limits
const float MAX_TARGET_ANGLE = 5.0;
const float MAX_TRAVEL_ANGLE = 10.0;
const float MAX_PWM_OUTPUT = 70.0;
const float MIN_DIST_MM = 15.0;
const float MAX_DIST_MM = 525.0;

// State Variables
volatile long encoderCount = 0;
long zeroOffset = 0;

float theta = 0.0, thetaPrev = 0.0, thetaVel = 0.0, thetaDesired = 0.0;
float filteredDistMM = CENTER_DISTANCE_MM;
float ballPos = 0.0, prevBallPos = 0.0, ballVel = 0.0;

bool active = false;
bool sensorValid = false;
bool firstReading = true;
int rangeStatus = -1;

unsigned long lastSensor = 0;
unsigned long lastControl = 0;
unsigned long lastPrint = 0;

void encoderISR() {
  if (digitalRead(ENC_B) == HIGH) encoderCount++;
  else encoderCount--;
}

long readEncoder() {
  noInterrupts();
  long c = encoderCount;
  interrupts();
  return c;
}

void stopMotor() {
  esc.writeMicroseconds(NEUTRAL);
}

void updateToF() {
  if (!lox.isRangeComplete()) return;
  unsigned long now = millis();

  uint16_t raw = lox.readRangeResult();
  rangeStatus = lox.readRangeStatus();

  // Accept Status 0 (clean) and 2 (weak signal on curved ball) within beam bounds
  if ((rangeStatus != 0 && rangeStatus != 2) ||
      raw < MIN_DIST_MM || raw > MAX_DIST_MM || raw == 65535) {
    sensorValid = false;
    return;
  }

  float dt = (now - lastSensor) / 1000.0;
  if (firstReading || dt <= 0.0) {
    filteredDistMM = raw;
    ballPos = SENSOR_DIRECTION * (filteredDistMM - CENTER_DISTANCE_MM) / 1000.0;
    prevBallPos = ballPos;
    ballVel = 0.0;
    firstReading = false;
  } else {
    filteredDistMM = 0.7 * filteredDistMM + 0.3 * raw;
    ballPos = SENSOR_DIRECTION * (filteredDistMM - CENTER_DISTANCE_MM) / 1000.0;
    float rawVel = (ballPos - prevBallPos) / dt;
    ballVel = 0.8 * ballVel + 0.2 * rawVel;
    prevBallPos = ballPos;
  }

  lastSensor = now;
  sensorValid = true;
}

void setup() {
  Serial.begin(115200);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(LIMIT_LEFT, INPUT_PULLUP);
  pinMode(LIMIT_RIGHT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, RISING);

  esc.attach(ESC_PIN);
  stopMotor();

  Wire.begin();
  #if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(5000, true);
  #endif

  if (!lox.begin() || !lox.startRangeContinuous(50)) {
    Serial.println(F("FAULT: VL53L0X init failed!"));
    while (1);
  }

  delay(3000);  // Arm ESC
  lastControl = millis();
  Serial.println(F("STAGE 15: POWERED BALL BALANCE"));
  Serial.println(F("Level beam, place ball, send 'z' to START | 's' to STOP"));
}

void loop() {
  bool leftHit = digitalRead(LIMIT_LEFT) == HIGH;
  bool rightHit = digitalRead(LIMIT_RIGHT) == HIGH;

  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'z' || cmd == 'Z') {
      zeroOffset = readEncoder();
      theta = thetaPrev = thetaVel = 0.0;
      firstReading = true;
      active = true;
      Serial.println(F("ZEROED & ACTIVE"));
    } else if (cmd == 's' || cmd == 'S') {
      active = false;
      stopMotor();
      Serial.println(F("STOPPED"));
    }
  }

  updateToF();

  unsigned long now = millis();
  if (now - lastControl >= 20) {
    float dt = (now - lastControl) / 1000.0;
    lastControl = now;

    theta = (readEncoder() - zeroOffset) * 360.0 / TICKS_PER_REV;
    float rawThetaVel = (theta - thetaPrev) / dt;
    thetaVel = 0.8 * thetaVel + 0.2 * rawThetaVel;
    thetaPrev = theta;

    // Software travel cutoff
    if (active && abs(theta) > MAX_TRAVEL_ANGLE) {
      active = false;
      stopMotor();
      Serial.println(F("FAULT: MAX TRAVEL EXCEEDED"));
    }

    int cmdPWM = NEUTRAL;

    if (active) {
      // Outer PD: Ball Position -> Target Angle
      if (sensorValid && (now - lastSensor <= 250)) {
        float ballError = -ballPos;
        if (abs(ballError * 1000.0) <= CENTER_TOLERANCE_MM && abs(ballVel) < 0.02) {
          thetaDesired = 0.0;
        } else {
          thetaDesired = ANGLE_DIRECTION * (Kp_ball * ballError - Kd_ball * ballVel);
        }
      } else {
        thetaDesired = 0.0;  // Level beam if ball is lost
      }
      thetaDesired = constrain(thetaDesired, -MAX_TARGET_ANGLE, MAX_TARGET_ANGLE);

      // Inner PD: Target Angle -> ESC PWM
      float angleError = thetaDesired - theta;
      float output = Kp_theta * angleError - Kd_theta * thetaVel;
      output = constrain(output, -MAX_PWM_OUTPUT, MAX_PWM_OUTPUT);

      // Directional limit-switch block
      int signedOut = MOTOR_POLARITY * (int)output;
      if ((signedOut < 0 && leftHit) || (signedOut > 0 && rightHit)) {
        signedOut = 0;
      }

      cmdPWM = NEUTRAL + signedOut;
      esc.writeMicroseconds(cmdPWM);
    } else {
      stopMotor();
    }

    if (now - lastPrint >= 200) {
      lastPrint = now;
      Serial.print(F("Dist:"));
      Serial.print(filteredDistMM, 0);
      Serial.print(F(" | St:"));
      Serial.print(rangeStatus);
      Serial.print(F(" | Tgt:"));
      Serial.print(thetaDesired, 1);
      Serial.print(F(" | Ang:"));
      Serial.print(theta, 1);
      Serial.print(F(" | PWM:"));
      Serial.print(cmdPWM);
      Serial.print(F(" | Act:"));
      Serial.println(active ? F("YES") : F("NO"));
    }
  }
}