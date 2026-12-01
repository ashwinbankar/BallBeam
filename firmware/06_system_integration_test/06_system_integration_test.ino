#include <Servo.h>
#include <Adafruit_VL53L0X.h>

Servo esc;
Adafruit_VL53L0X lox = Adafruit_VL53L0X();

const int ESC_PIN = 9;
const int ENC_A = 2;
const int ENC_B = 3;
const int LIMIT_LEFT = 4;
const int LIMIT_RIGHT = 5;

volatile long encoderCount = 0;

void readEncoder() {
  if (digitalRead(ENC_B) == HIGH) encoderCount++;
  else encoderCount--;
}

void setup() {
  Serial.begin(115200);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(LIMIT_LEFT, INPUT_PULLUP);
  pinMode(LIMIT_RIGHT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), readEncoder, RISING);

  esc.attach(ESC_PIN);
  esc.writeMicroseconds(1500); // Hold neutral

  if (!lox.begin()) {
    Serial.println(F("VL53L0X init failed! Check wiring."));
    while (1);
  }
  Serial.println(F("All systems initialized."));
}

void loop() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);

  noInterrupts();
  long count = encoderCount;
  interrupts();

  bool leftHit = (digitalRead(LIMIT_LEFT) == HIGH);
  bool rightHit = (digitalRead(LIMIT_RIGHT) == HIGH);

  Serial.print(F("ToF(mm): "));
  if (measure.RangeStatus != 4) Serial.print(measure.RangeMilliMeter);
  else Serial.print(F("OOR"));

  Serial.print(F(" | Enc: "));
  Serial.print(count);
  Serial.print(F(" | L: "));
  Serial.print(leftHit ? F("HIT") : F("OK"));
  Serial.print(F(" | R: "));
  Serial.println(rightHit ? F("HIT") : F("OK"));

  delay(100);
}