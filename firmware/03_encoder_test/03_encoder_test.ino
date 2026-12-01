const int ENC_A = 2;
const int ENC_B = 3;

volatile long encoderCount = 0;

void readEncoder() {
  if (digitalRead(ENC_B) == HIGH) {
    encoderCount++;
  } else {
    encoderCount--;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), readEncoder, RISING);
  Serial.println("Encoder test ready. Turn the motor shaft.");
}

void loop() {
  noInterrupts();
  long count = encoderCount;
  interrupts();

  Serial.print("Count: ");
  Serial.println(count);
  delay(100);
}