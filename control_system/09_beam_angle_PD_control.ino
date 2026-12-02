
#include <Servo.h>

// Existing hardware configuration
const int ESC_PIN = 9;
const int ENC_A = 2;
const int ENC_B = 3;
const int LIMIT_LEFT = 4;
const int LIMIT_RIGHT = 5;

const int NEUTRAL = 1500;
const float TICKS_PER_REV = 696.55;

// Initial illustrative PD gains
float Kp = 15.0;
float Kd = 0.5;

// Controller parameters
const float MAX_ANGLE = 5.0;
const float MAX_OUTPUT = 100.0;
const float DT = 0.02;

// Encoder variables
volatile long encoderCount = 0;
long zeroOffset = 0;

// Control variables
float targetAngle = 0.0;
float currentAngle = 0.0;
float previousAngle = 0.0;
float angularVelocity = 0.0;
float error = 0.0;
float controlOutput = 0.0;

bool calibrated = false;
bool fault = false;

unsigned long lastUpdate = 0;
unsigned long lastPrint = 0;

Servo esc;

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

  Serial.println("Beam PD Controller - DRY RUN");
  Serial.println("z: Calibrate horizontal");
  Serial.println("f: Target +3 degrees");
  Serial.println("r: Target -3 degrees");
  Serial.println("h: Target horizontal");
  Serial.println("s: Disable controller");
}

void loop() {

  // Motor stays neutral during dry-run testing
  esc.writeMicroseconds(NEUTRAL);

  // Limit switch fault detection
  if (digitalRead(LIMIT_LEFT) == HIGH ||
      digitalRead(LIMIT_RIGHT) == HIGH) {
    fault = true;
  }

  // Serial commands
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == 'z' && !fault) {
      zeroOffset = readEncoder();
      currentAngle = 0;
      previousAngle = 0;
      angularVelocity = 0;
      targetAngle = 0;
      calibrated = true;
      Serial.println("Horizontal calibrated");
    }

    if (cmd == 'f') targetAngle = 3.0;
    if (cmd == 'r') targetAngle = -3.0;
    if (cmd == 'h') targetAngle = 0.0;

    if (cmd == 's') {
      calibrated = false;
      targetAngle = 0;
    }
  }

  unsigned long now = millis();

  if (now - lastUpdate >= 20) {

    float dt = (now - lastUpdate) / 1000.0;
    lastUpdate = now;

    // Encoder-to-angle conversion
    currentAngle =
      (readEncoder() - zeroOffset)
      * 360.0 / TICKS_PER_REV;

    // Angular velocity estimation
    float rawVelocity =
      (currentAngle - previousAngle) / dt;

    // Low-pass filtering
    angularVelocity =
      0.8 * angularVelocity +
      0.2 * rawVelocity;

    previousAngle = currentAngle;

    // Limit desired angle
    targetAngle = constrain(
      targetAngle, -MAX_ANGLE, MAX_ANGLE
    );

    // PD control law
    error = targetAngle - currentAngle;

    controlOutput =
      Kp * error - Kd * angularVelocity;

    // Output saturation
    controlOutput = constrain(
      controlOutput, -MAX_OUTPUT, MAX_OUTPUT
    );

    // Safety override
    if (!calibrated || fault) {
      controlOutput = 0;
    }

    int proposedPWM =
      NEUTRAL + (int)controlOutput;

    // Serial telemetry
    if (now - lastPrint >= 200) {
      lastPrint = now;

      Serial.print("Target:");
      Serial.print(targetAngle, 2);

      Serial.print(" | Actual:");
      Serial.print(currentAngle, 2);

      Serial.print(" | Error:");
      Serial.print(error, 2);

      Serial.print(" | Velocity:");
      Serial.print(angularVelocity, 2);

      Serial.print(" | Proposed PWM:");
      Serial.print(proposedPWM);

      Serial.print(" | Fault:");
      Serial.println(fault ? "YES" : "NO");
    }
  }
}
