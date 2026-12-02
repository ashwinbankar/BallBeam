#include <Adafruit_VL53L0X.h>

Adafruit_VL53L0X lox = Adafruit_VL53L0X();
int distance;

void setup() {
  Serial.begin(115200);

  if (!lox.begin()) {
    Serial.println("Failed to find VL53L0X! Check wiring.");
    while (1);
  }

  Serial.println("VL53L0X ready.");
}

void loop() {
  VL53L0X_RangingMeasurementData_t measure;

  lox.rangingTest(&measure, false);

  if (measure.RangeStatus != 4) {
    //Serial.print("Distance (mm): ");
    //Serial.println(measure.RangeMilliMeter);
  } else {
    Serial.println("Out of range");
  }
    Serial.print("Variable_1:");
  Serial.print(measure.RangeMilliMeter);
  Serial.print(",");
  Serial.print("Variable_2:");
  Serial.println(400);
  Serial.print(",");
  Serial.print("Variable_3:");
  Serial.println(0);
  
  delay(1);
}