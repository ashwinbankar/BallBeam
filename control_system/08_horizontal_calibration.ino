
#include <Servo.h>

// Pin configuration
const int ESC_PIN = 9;
const int ENC_A = 2;
const int ENC_B = 3;
const int LIMIT_LEFT = 4;
const int LIMIT_RIGHT = 5;

// Encoder configuration
const float TICKS_PER_REV = 696.55;
volatile long encoderCount = 0;
long zeroOffset = 0;

Servo esc;

// Encoder interrupt
void encoderISR() {
  if (digitalRead(ENC_B) == HIGH) {
    encoderCount++;
  } else {
    encoderCount--;
  }
}

// Safely read encoder
long getEncoderCount() {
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
    encoderISR,
    RISING
  );

  esc.attach(ESC_PIN);
  esc.writeMicroseconds(1500);

  Serial.println("Horizontal Calibration Ready");
  Serial.println("Send z to set current position as zero.");
}

void loop() {
  // Motor remains neutral throughout calibration
  esc.writeMicroseconds(1500);

  long count = getEncoderCount();

  // Manual horizontal zeroing
  if (Serial.available() > 0) {
    char command = Serial.read();

    if (command == 'z' || command == 'Z') {
      zeroOffset = getEncoderCount();
      Serial.println("Horizontal reference recorded!");
    }
  }

  // Calculate relative beam angle
  float angle =
    (count - zeroOffset) * 360.0 / TICKS_PER_REV;

  bool leftHit = digitalRead(LIMIT_LEFT) == HIGH;
  bool rightHit = digitalRead(LIMIT_RIGHT) == HIGH;

  Serial.print("Count: ");
  Serial.print(count);

  Serial.print(" | Angle: ");
  Serial.print(angle, 2);

  Serial.print(" | Left: ");
  Serial.print(leftHit ? "HIT" : "OK");

  Serial.print(" | Right: ");
  Serial.println(rightHit ? "HIT" : "OK");

  delay(100);
}
