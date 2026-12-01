const int LIMIT_LEFT = 4;
const int LIMIT_RIGHT = 5;

void setup() {
  Serial.begin(115200);
  pinMode(LIMIT_LEFT, INPUT_PULLUP);
  pinMode(LIMIT_RIGHT, INPUT_PULLUP);
  Serial.println("Limit switch test ready (NC logic).");
}

void loop() {
  // With NC wiring + INPUT_PULLUP: LOW = unpressed (OK), HIGH = pressed (TRIGGERED)
  bool leftTriggered = (digitalRead(LIMIT_LEFT) == HIGH);
  bool rightTriggered = (digitalRead(LIMIT_RIGHT) == HIGH);

  Serial.print("Left: ");
  Serial.print(leftTriggered ? "TRIGGERED" : "OK");
  Serial.print("  |  Right: ");
  Serial.println(rightTriggered ? "TRIGGERED" : "OK");

  delay(150);
}