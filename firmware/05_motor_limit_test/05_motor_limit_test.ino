#include <Servo.h>

Servo esc;
const int ESC_PIN = 9;
const int LIMIT_LEFT = 4;
const int LIMIT_RIGHT = 5;

int targetPulse = 1500; // Start at neutral

void setup() {
  Serial.begin(115200);
  pinMode(LIMIT_LEFT, INPUT_PULLUP);
  pinMode(LIMIT_RIGHT, INPUT_PULLUP);

  esc.attach(ESC_PIN);
  esc.writeMicroseconds(1500);
  delay(3000); // Arm ESC
  Serial.println("Ready. Type 'f' (forward), 'r' (reverse), or 's' (stop).");
}

void loop() {
  bool leftHit = (digitalRead(LIMIT_LEFT) == HIGH);
  bool rightHit = (digitalRead(LIMIT_RIGHT) == HIGH);

  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'f') targetPulse = 1580;
    else if (cmd == 'r') targetPulse = 1420;
    else if (cmd == 's') targetPulse = 1500;
  }

  // Safety override: stop immediately if either limit switch is triggered
  if (leftHit || rightHit) {
    targetPulse = 1500;
    esc.writeMicroseconds(1500);
    Serial.println("LIMIT TRIGGERED - MOTOR STOPPED");
    delay(200);
    return;
  }

  esc.writeMicroseconds(targetPulse);
  delay(20);
}