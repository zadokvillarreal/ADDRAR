#include <ESP32Servo.h>

// RC PWM input pins (from receiver servo channel outputs) — ESP32-S3-DevKitC-1U
#define CH_THRUST_PIN  15   // throttle — receiver CH3
#define CH_TURN_PIN    16   // steering — receiver CH1

// Test: L1 and R1 only (outside motors)
#define ESC_L1 1    // purple — left outside
#define ESC_R1 5    // orange — right outside

Servo escL1;
Servo escR1;

unsigned long lastSignalTime = 0;
unsigned long lastPrintTime  = 0;

void setup() {
  Serial.begin(115200);

  pinMode(CH_THRUST_PIN, INPUT);
  pinMode(CH_TURN_PIN,   INPUT);

  escL1.setPeriodHertz(50);
  escR1.setPeriodHertz(50);

  escL1.attach(ESC_L1, 1000, 2000);
  escR1.attach(ESC_R1, 1000, 2000);

  armAllMotors();
  delay(3000);

  stopAllMotors();
  Serial.println("Boat Ready — ESCs Armed");
}

void loop() {
  int steering = pulseIn(CH_TURN_PIN,   HIGH, 25000);
  int throttle = pulseIn(CH_THRUST_PIN, HIGH, 25000);

  // Signal loss failsafe
  if (steering != 0 || throttle != 0) {
    lastSignalTime = millis();
  }
  if (millis() - lastSignalTime > 500) {
    stopAllMotors();
    Serial.println("SIGNAL LOST — Motors stopped");
    return;
  }

  if (steering == 0) steering = 1500;
  if (throttle == 0) throttle = 1500;

  // Deadband
  int db = 30;
  int th = throttle - 1500;
  int st = steering - 1500;
  if (abs(th) < db) th = 0;
  if (abs(st) < db) st = 0;

  // Mix
  int mixL = th + st;
  int mixR = th - st;
  int maxVal = max(abs(mixL), abs(mixR));
  if (maxVal > 500) {
    mixL = mixL * 500 / maxVal;
    mixR = mixR * 500 / maxVal;
  }

  int leftOutput  = constrain(1500 + mixL, 1000, 2000);
  int rightOutput = constrain(1500 + mixR, 1000, 2000);

  static float smoothLeft = 1500, smoothRight = 1500;
  smoothLeft  = smoothLeft  * 0.7 + leftOutput  * 0.3;
  smoothRight = smoothRight * 0.7 + rightOutput * 0.3;

  escL1.writeMicroseconds((int)smoothLeft);
  escR1.writeMicroseconds((int)smoothRight);

  if (millis() - lastPrintTime > 100) {
    lastPrintTime = millis();
    Serial.print("ST:"); Serial.print(steering);
    Serial.print(" TH:"); Serial.print(throttle);
    Serial.print(" | ESC L:"); Serial.print((int)smoothLeft);
    Serial.print(" R:"); Serial.println((int)smoothRight);
  }

  delay(3);
}

void armAllMotors() {
  escL1.writeMicroseconds(1000);
  escR1.writeMicroseconds(1000);
}

void stopAllMotors() {
  escL1.writeMicroseconds(1500);
  escR1.writeMicroseconds(1500);
}
