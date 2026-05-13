// PIN TEST — Tests one ESC pin at a time
// Plug ONE ESC signal wire into the pin shown on Serial Monitor
// That motor should spin. If it doesn't, the wire is in the wrong pin.

#include <ESP32Servo.h>

// All the pins we think we're using
int pins[] = {1, 2, 4, 5, 6, 7};
String names[] = {"GPIO1 (purple L1)", "GPIO2 (blue L2)", "GPIO4 (green L3)", "GPIO5 (orange R1)", "GPIO6 (white R2)", "GPIO7 (grey R3)"};
int numPins = 6;

Servo testServo;
int currentPin = 0;

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("=== PIN TEST ===");
  Serial.println("Each pin will run for 5 seconds at low power.");
  Serial.println("Watch which motor spins.");
  Serial.println("");
}

void loop() {
  if (currentPin >= numPins) {
    Serial.println("=== TEST COMPLETE ===");
    Serial.println("Note which motors spun on which pin.");
    while(1) delay(1000);
  }

  int pin = pins[currentPin];

  Serial.print(">>> Testing ");
  Serial.print(names[currentPin]);
  Serial.println(" — motor should spin NOW");

  testServo.setPeriodHertz(50);
  testServo.attach(pin, 1000, 2000);

  // Arm
  testServo.writeMicroseconds(1000);
  delay(2000);

  // Spin at low power
  testServo.writeMicroseconds(1200);
  delay(5000);

  // Stop
  testServo.writeMicroseconds(1000);
  delay(1000);

  testServo.detach();

  Serial.println("    Stopped. Moving to next pin...");
  Serial.println("");

  currentPin++;
  delay(2000);
}
