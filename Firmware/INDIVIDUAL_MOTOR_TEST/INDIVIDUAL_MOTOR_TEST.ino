/*
  INDIVIDUAL_MOTOR_TEST.ino — ESP32-S3 — ADDRAR IV

  Spins each of the 6 motors, one at a time, at low throttle.
  Uses native LEDC (no ESP32Servo — has GPIO issues on S3).

  Sequence:
    1. Arm all ESCs (1000µs) for 4 seconds
    2. Spin each motor for 3 seconds at 1150µs
    3. 2 second pause between motors
    4. Repeat forever

  Motor layout (back of boat, L→R):
    L1(1) — L2(2) — L3(4) — R3(7) — R2(6) — R1(5)
*/

#define LEDC_FREQ      50
#define LEDC_BITS      14
#define LEDC_MAX_DUTY  16384
#define US_TO_DUTY(us) ((uint32_t)((us) * LEDC_MAX_DUTY / 20000))

#define ESC_MIN_US   1000
#define ESC_TEST_US  1070   // barely above ESC deadband — slow crawl
#define ESC_ARM_MS   4000
#define SPIN_MS      3000
#define PAUSE_MS     2000

const int ESC_PINS[] = {1, 2, 4, 7, 6, 5};
const char* ESC_NAMES[] = {
  "L1 (GPIO 1, Purple)",
  "L2 (GPIO 2, Blue)",
  "L3 (GPIO 4, Green)",
  "R3 (GPIO 7, Grey)",
  "R2 (GPIO 6, White)",
  "R1 (GPIO 5, Orange)"
};
const int NUM_ESCS = 6;

void escWrite(int pin, int us) {
  us = constrain(us, 800, 2200);
  ledcWrite(pin, US_TO_DUTY(us));
}

void stopAll() {
  for (int i = 0; i < NUM_ESCS; i++) {
    escWrite(ESC_PINS[i], ESC_MIN_US);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== INDIVIDUAL MOTOR TEST ===");

  for (int i = 0; i < NUM_ESCS; i++) {
    bool ok = ledcAttach(ESC_PINS[i], LEDC_FREQ, LEDC_BITS);
    Serial.print("[LEDC] Pin ");
    Serial.print(ESC_PINS[i]);
    Serial.println(ok ? " attached OK" : " ATTACH FAILED");
  }

  Serial.println("[ESC] Arming all motors (1000µs for 4s)...");
  stopAll();
  delay(ESC_ARM_MS);
  Serial.println("[ESC] Armed. Starting test loop.\n");
}

void loop() {
  for (int i = 0; i < NUM_ESCS; i++) {
    Serial.print(">>> Spinning ");
    Serial.println(ESC_NAMES[i]);

    escWrite(ESC_PINS[i], ESC_TEST_US);
    delay(SPIN_MS);
    escWrite(ESC_PINS[i], ESC_MIN_US);

    Serial.println("    stopped.\n");
    delay(PAUSE_MS);
  }

  Serial.println("--- Loop complete, restarting ---\n");
  delay(1000);
}
