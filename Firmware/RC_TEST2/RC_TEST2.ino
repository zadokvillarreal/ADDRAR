#include <ESP32Servo.h>

// RC PWM input pins (from receiver servo channel outputs) — ESP32-S3-DevKitC-1U
#define CH_THRUST_PIN  15   // throttle — receiver CH3 (blue wire)
#define CH_TURN_PIN    16   // steering — receiver CH1 (green wire)

// ESC output pins — Left side (outside → inside)
#define ESC_L1  1    // purple — left outside
#define ESC_L2  2    // blue   — left middle
#define ESC_L3  4    // green  — left inner

// ESC output pins — Right side (outside → inside)
#define ESC_R1  5    // orange — right outside
#define ESC_R2  6    // white  — right middle
#define ESC_R3  7    // grey   — right inner

Servo escL1, escL2, escL3;
Servo escR1, escR2, escR3;

// Shared between cores
volatile int throttleValue = 0;
volatile unsigned long lastThrottleTime = 0;

unsigned long lastSteeringTime = 0;
unsigned long lastPrintTime = 0;

// Core 0 task: reads throttle continuously
void throttleTask(void *param) {
  pinMode(CH_THRUST_PIN, INPUT);
  for (;;) {
    int val = pulseIn(CH_THRUST_PIN, HIGH, 25000);
    if (val >= 900 && val <= 2100) {
      throttleValue = val;
      lastThrottleTime = millis();
    }
    delay(1);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(CH_TURN_PIN, INPUT);

  // Launch throttle reading on core 0
  xTaskCreatePinnedToCore(throttleTask, "throttle", 2048, NULL, 1, NULL, 0);

  escL1.setPeriodHertz(50); escL1.attach(ESC_L1, 1000, 2000);
  escL2.setPeriodHertz(50); escL2.attach(ESC_L2, 1000, 2000);
  escL3.setPeriodHertz(50); escL3.attach(ESC_L3, 1000, 2000);
  escR1.setPeriodHertz(50); escR1.attach(ESC_R1, 1000, 2000);
  escR2.setPeriodHertz(50); escR2.attach(ESC_R2, 1000, 2000);
  escR3.setPeriodHertz(50); escR3.attach(ESC_R3, 1000, 2000);

  armAllMotors();
  delay(3000);

  stopAllMotors();
  Serial.println("Boat Ready — All 6 ESCs Armed");
}

void loop() {
  int steering = pulseIn(CH_TURN_PIN, HIGH, 25000);
  int throttle = throttleValue;

  // Track last valid signal times
  if (steering >= 900 && steering <= 2100) {
    lastSteeringTime = millis();
  }

  // Failsafe: only if BOTH signals lost for 500ms
  bool steeringLost = (millis() - lastSteeringTime > 500);
  bool throttleLost = (millis() - lastThrottleTime > 500);

  if (steeringLost && throttleLost) {
    stopAllMotors();
    if (millis() - lastPrintTime > 500) {
      lastPrintTime = millis();
      Serial.println("SIGNAL LOST — Motors stopped");
    }
    return;
  }

  // Use last valid values if current read is bad
  if (steering < 900 || steering > 2100) steering = 1500;
  if (throttle < 900 || throttle > 2100) throttle = 1000;

  // Throttle: 1000 = no throttle, 2000 = full throttle
  int power = throttle - 1000;
  if (power < 30) power = 0;  // deadband

  // Steering: 1500 = center, 1000 = full left, 2000 = full right
  int turn = steering - 1500;
  if (abs(turn) < 30) turn = 0;  // deadband

  // Mix: apply steering as differential
  int leftPower  = power;
  int rightPower = power;

  if (turn > 0) {
    // Turning right — reduce right side
    rightPower = power - (turn * power / 500);
  } else if (turn < 0) {
    // Turning left — reduce left side
    leftPower = power - ((-turn) * power / 500);
  }

  leftPower  = constrain(leftPower, 0, 1000);
  rightPower = constrain(rightPower, 0, 1000);

  // Convert back to ESC microseconds (1000-2000)
  int L = 1000 + leftPower;
  int R = 1000 + rightPower;

  escL1.writeMicroseconds(L);
  escL2.writeMicroseconds(L);
  escL3.writeMicroseconds(L);
  escR1.writeMicroseconds(R);
  escR2.writeMicroseconds(R);
  escR3.writeMicroseconds(R);

  if (millis() - lastPrintTime > 100) {
    lastPrintTime = millis();
    Serial.print("ST:"); Serial.print(steering);
    Serial.print(" TH:"); Serial.print(throttle);
    Serial.print(" | ESC L:"); Serial.print(L);
    Serial.print(" R:"); Serial.println(R);
  }

  delay(3);
}

void armAllMotors() {
  escL1.writeMicroseconds(1000); escL2.writeMicroseconds(1000); escL3.writeMicroseconds(1000);
  escR1.writeMicroseconds(1000); escR2.writeMicroseconds(1000); escR3.writeMicroseconds(1000);
}

void stopAllMotors() {
  escL1.writeMicroseconds(1000); escL2.writeMicroseconds(1000); escL3.writeMicroseconds(1000);
  escR1.writeMicroseconds(1000); escR2.writeMicroseconds(1000); escR3.writeMicroseconds(1000);
}
