#include <Servo.h>

// Hardware Pins
const int ESC_PIN = 13;
const int ENC_A = 2;
const int ENC_B = 3;
const int LIMIT_LEFT = 4;   // NC fail-safe (HIGH = HIT), negative direction
const int LIMIT_RIGHT = 5;  // NC fail-safe (HIGH = HIT), positive direction

// Motor & Encoder Parameters
const int NEUTRAL = 1500;
const float TICKS_PER_REV = 696.55;

// Inner-Loop PD Gains
float Kp = 15.0;
float Kd = 0.5;

// Safety Limits
const float MAX_TARGET_ANGLE = 5.0;
const float MAX_TRAVEL_ANGLE = 10.0;
const float MAX_PWM = 60.0;  // Clamps ESC to 1440-1560 us

// State Variables
volatile long encoderCount = 0;
long zeroOffset = 0;

float targetAngle = 0.0;
float currentAngle = 0.0;
float previousAngle = 0.0;
float angularVelocity = 0.0;

bool active = false;
bool fault = false;

unsigned long lastUpdate = 0;
unsigned long lastPrint = 0;

Servo esc;

void encoderISR() {
  if (digitalRead(ENC_B) == HIGH) encoderCount++;
  else encoderCount--;
}

long readEncoder() {
  noInterrupts();
  long count = encoderCount;
  interrupts();
  return count;
}

void stopMotor() {
  esc.writeMicroseconds(NEUTRAL);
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
  delay(3000);  // Arm ESC

  Serial.println(F("STAGE 14: POWERED ANGLE PD"));
  Serial.println(F("z: Zero & enable | f: +3 deg | r: -3 deg | h: 0 deg | s: Stop"));
  lastUpdate = millis();
}

void loop() {
  bool leftHit = digitalRead(LIMIT_LEFT) == HIGH;
  bool rightHit = digitalRead(LIMIT_RIGHT) == HIGH;

  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'z' || cmd == 'Z') {
      zeroOffset = readEncoder();
      currentAngle = 0.0;
      previousAngle = 0.0;
      angularVelocity = 0.0;
      targetAngle = 0.0;
      fault = false;
      active = true;
      Serial.println(F("ZEROED & ENABLED"));
    } else if (cmd == 'f') {
      targetAngle = 3.0;
    } else if (cmd == 'r') {
      targetAngle = -3.0;
    } else if (cmd == 'h') {
      targetAngle = 0.0;
    } else if (cmd == 's') {
      active = false;
      targetAngle = 0.0;
      stopMotor();
      Serial.println(F("STOPPED"));
    }
  }

  unsigned long now = millis();
  if (now - lastUpdate >= 20) {
    float dt = (now - lastUpdate) / 1000.0;
    lastUpdate = now;

    currentAngle = (readEncoder() - zeroOffset) * 360.0 / TICKS_PER_REV;
    float rawVel = (currentAngle - previousAngle) / dt;
    angularVelocity = 0.8 * angularVelocity + 0.2 * rawVel;
    previousAngle = currentAngle;

    // Software travel fault
    if (active && abs(currentAngle) > MAX_TRAVEL_ANGLE) {
      fault = true;
      active = false;
      stopMotor();
      Serial.println(F("FAULT: MAX TRAVEL EXCEEDED"));
    }

    int cmdPWM = NEUTRAL;

    if (active && !fault) {
      targetAngle = constrain(targetAngle, -MAX_TARGET_ANGLE, MAX_TARGET_ANGLE);
      float error = targetAngle - currentAngle;
      float output = Kp * error - Kd * angularVelocity;
      output = constrain(output, -MAX_PWM, MAX_PWM);

      // Directional limit-switch block
      if ((output < 0 && leftHit) || (output > 0 && rightHit)) {
        output = 0;
      }

      cmdPWM = NEUTRAL + (int)output;
      esc.writeMicroseconds(cmdPWM);
    } else {
      stopMotor();
    }

    if (now - lastPrint >= 200) {
      lastPrint = now;
      Serial.print(F("Tgt:"));
      Serial.print(targetAngle, 1);
      Serial.print(F(" | Act:"));
      Serial.print(currentAngle, 2);
      Serial.print(F(" | PWM:"));
      Serial.print(cmdPWM);
      Serial.print(F(" | L:"));
      Serial.print(leftHit ? F("HIT") : F("OK"));
      Serial.print(F(" | R:"));
      Serial.print(rightHit ? F("HIT") : F("OK"));
      Serial.print(F(" | Active:"));
      Serial.println(active ? F("YES") : F("NO"));
    }
  }
}