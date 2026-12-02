// i can physically displace the beam and run this code and set z for encoder zero right

#include <Servo.h>

Servo esc;

// ========================================
// HARDWARE PINS
// ========================================
const int ESC_PIN = 9;
const int ENC_A = 2;
const int ENC_B = 3;
const int LIMIT_LEFT = 4;
const int LIMIT_RIGHT = 5;

// ========================================
// MOTOR PARAMETERS
// ========================================
const int NEUTRAL = 1500;
const int FORWARD_PWM = 1550;
const int REVERSE_PWM = 1450;

const unsigned long JOG_DURATION = 300;
const float TICKS_PER_REV = 696.55;

// ========================================
// SYSTEM VARIABLES
// ========================================
volatile long encoderCount = 0;

long countBeforeJog = 0;

bool fault = false;
bool moving = false;

int currentPWM = NEUTRAL;

unsigned long startTime = 0;
unsigned long lastPrint = 0;

// ========================================
// ENCODER INTERRUPT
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
// MOTOR FUNCTIONS
// ========================================
void stopMotor() {
  currentPWM = NEUTRAL;
  esc.writeMicroseconds(NEUTRAL);
  moving = false;
}

void startJog(int pwm) {

  countBeforeJog = readEncoder();

  currentPWM = pwm;
  esc.writeMicroseconds(pwm);

  startTime = millis();
  moving = true;
}

// ========================================
// DISPLAY STATUS
// ========================================
void printStatus() {

  long count = readEncoder();

  float angle =
      count * 360.0 / TICKS_PER_REV;

  Serial.print(F("Count: "));
  Serial.print(count);

  Serial.print(F(" | Angle: "));
  Serial.print(angle, 2);

  Serial.print(F(" | A: "));
  Serial.print(digitalRead(ENC_A));

  Serial.print(F(" | B: "));
  Serial.print(digitalRead(ENC_B));

  Serial.print(F(" | PWM: "));
  Serial.print(currentPWM);

  Serial.print(F(" | Left: "));
  Serial.print(
    digitalRead(LIMIT_LEFT) == HIGH
    ? "HIT" : "OK"
  );

  Serial.print(F(" | Right: "));
  Serial.print(
    digitalRead(LIMIT_RIGHT) == HIGH
    ? "HIT" : "OK"
  );

  Serial.print(F(" | Fault: "));
  Serial.println(fault ? "YES" : "NO");
}

// ========================================
// SETUP
// ========================================
void setup() {

  Serial.begin(115200);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  pinMode(LIMIT_LEFT, INPUT_PULLUP);
  pinMode(LIMIT_RIGHT, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    encoderISR,
    RISING
  );

  esc.attach(ESC_PIN);
  stopMotor();

  delay(3000);

  Serial.println(F("========================"));
  Serial.println(F("STAGE 13 - MOTOR TEST"));
  Serial.println(F("========================"));

  Serial.println(F("j : Forward jog"));
  Serial.println(F("k : Reverse jog"));
  Serial.println(F("z : Reset encoder")); 
  Serial.println(F("s : Stop motor"));
  Serial.println(F("p : Print status"));

  printStatus();
}

// ========================================
// MAIN LOOP
// ========================================
void loop() {

  // SAFETY CHECK
  bool leftHit =
      digitalRead(LIMIT_LEFT) == HIGH;

  bool rightHit =
      digitalRead(LIMIT_RIGHT) == HIGH;

  if (!fault && (leftHit || rightHit)) {

    fault = true;
    stopMotor();

    if (leftHit) {
      Serial.println(F("FAULT: LEFT SWITCH D4"));
    }

    if (rightHit) {
      Serial.println(F("FAULT: RIGHT SWITCH D5"));
    }
  }

  if (fault) {
    stopMotor();
  }

  // AUTOMATIC JOG STOP
  if (moving &&
      millis() - startTime >= JOG_DURATION) {

    stopMotor();

    long countAfterJog = readEncoder();

    Serial.println(F("Jog completed"));

    Serial.print(F("Count before: "));
    Serial.println(countBeforeJog);

    Serial.print(F("Count after: "));
    Serial.println(countAfterJog);

    Serial.print(F("Delta count: "));
    Serial.println(countAfterJog - countBeforeJog);

    printStatus();
  }

  // SERIAL COMMANDS
  if (Serial.available()) {

    char cmd = Serial.read();

    if (cmd == 's') {

      stopMotor();
      Serial.println(F("STOPPED"));
    }

    else if (cmd == 'p') {

      printStatus();
    }

    else if (cmd == 'z') {

      if (!moving && !fault) {

        resetEncoder();
        Serial.println(F("ENCODER ZEROED"));
        printStatus();
      }
    }

    else if (cmd == 'j' || cmd == 'k') {

      Serial.print(F("Command received: "));
      Serial.println(cmd);

      if (fault) {

        Serial.println(F("BLOCKED: SAFETY FAULT"));
      }

      else if (moving) {

        Serial.println(F("BLOCKED: MOTOR BUSY"));
      }

      else {

        int pwm =
            cmd == 'j'
            ? FORWARD_PWM
            : REVERSE_PWM;

        Serial.print(F("Commanded PWM: "));
        Serial.println(pwm);

        startJog(pwm);
      }
    }
  }

  // PERIODIC TELEMETRY
  if (!moving &&
      millis() - lastPrint >= 2000) {

    lastPrint = millis();
    printStatus();
  }
}
