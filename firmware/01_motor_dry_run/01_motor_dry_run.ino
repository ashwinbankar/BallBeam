#include <Servo.h>

Servo esc;
const int ESC_PIN = 9;

void setup() {
  esc.attach(ESC_PIN);
  esc.writeMicroseconds(1500); // Neutral signal to arm the ESC
  delay(3000);                 // Wait 3 seconds for arming
}

void loop() {
  esc.writeMicroseconds(1600); // Slow forward
  delay(2000);

  esc.writeMicroseconds(1500); // Stop
  delay(2000);

  esc.writeMicroseconds(1400); // Slow reverse
  delay(2000);

  esc.writeMicroseconds(1500); // Stop
  delay(2000);
}