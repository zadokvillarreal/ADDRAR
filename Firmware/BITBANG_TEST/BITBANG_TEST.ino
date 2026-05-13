/*
  BITBANG_TEST.ino — bare-metal PWM, no libraries
  ESP32-S3 — ADDRAR IV

  Manually toggles GPIO 1 (L1 motor) at 50Hz with 1100µs high pulse.
  No LEDC, no ESP32Servo, no analogWrite — just digitalWrite + delayMicroseconds.

  If this doesn't make L1 spin, the problem is physical (wiring, ESC, power),
  NOT the code.

  Before running:
    - Only L1's signal wire needs to be connected to GPIO 1
    - Main battery connected so ESCs have 22.2V
    - ESP32 GND tied to main ground bus bar

  What you should see:
    1. ESC beeps on power-up
    2. After flash + reset, ESC arms (5s of 1000µs from setup)
    3. ESC confirmation beep
    4. Motor spins slowly (1100µs) indefinitely
*/

#define SIGNAL_PIN   1     // L1 — GPIO 1

void setup() {
  Serial.begin(115200);
  pinMode(SIGNAL_PIN, OUTPUT);

  Serial.println("\n=== BITBANG TEST ===");
  Serial.println("Arming ESC (1000µs for 5s)...");

  // Arm: send 1000µs pulses for 5 seconds
  unsigned long armStart = millis();
  while (millis() - armStart < 5000) {
    digitalWrite(SIGNAL_PIN, HIGH);
    delayMicroseconds(1000);
    digitalWrite(SIGNAL_PIN, LOW);
    delayMicroseconds(19000);  // 20ms total = 50Hz
  }

  Serial.println("Armed. Now sending 1100µs (slow spin)...");
}

void loop() {
  // 1100µs high, 18900µs low = 50Hz, slow throttle
  digitalWrite(SIGNAL_PIN, HIGH);
  delayMicroseconds(1100);
  digitalWrite(SIGNAL_PIN, LOW);
  delayMicroseconds(18900);
}
