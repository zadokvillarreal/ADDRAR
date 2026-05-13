/*
  MOTOR_TEST.ino — ESC Throttle Calibration (All 6, Forward Only)

  Teaches all ESCs that 1000µs = stop, 2000µs = full.
  All ESCs must already be set to Forward Only mode.

  INSTRUCTIONS:
    1. Plug all 6 signal wires into ESP32
    2. DISCONNECT main batteries
    3. Flash this sketch
    4. Open Serial Monitor at 115200
    5. When it says "CONNECT MAIN BATTERIES NOW" — plug them in
    6. Listen for beeps, follow the prompts
*/

#define LEDC_FREQ  50
#define LEDC_BITS  14
#define US_TO_DUTY(us) ((uint32_t)((us) * 16384 / 20000))

const int ESC_PINS[] = {1, 2, 4, 5, 6, 7};
const int NUM_ESCS = 6;

void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println("=== ESC THROTTLE CALIBRATION ===\n");

  // Attach all pins
  for (int i = 0; i < NUM_ESCS; i++) {
    ledcAttach(ESC_PINS[i], LEDC_FREQ, LEDC_BITS);
  }

  // Step 1: Send MAX before ESCs have power
  Serial.println("STEP 1: Sending 2000µs (MAX) to all ESCs...");
  for (int i = 0; i < NUM_ESCS; i++) {
    ledcWrite(ESC_PINS[i], US_TO_DUTY(2000));
  }
  delay(1000);

  Serial.println("\n>>> CONNECT MAIN BATTERIES NOW <<<");
  Serial.println("Wait for beeps confirming MAX, then type anything and press Enter.\n");

  while (!Serial.available()) delay(100);
  while (Serial.available()) Serial.read();

  // Step 2: Send MIN
  Serial.println("STEP 2: Sending 1000µs (MIN) to all ESCs...");
  for (int i = 0; i < NUM_ESCS; i++) {
    ledcWrite(ESC_PINS[i], US_TO_DUTY(1000));
  }

  Serial.println("Wait for confirmation beeps...\n");
  delay(5000);

  Serial.println("Calibration done. Testing each motor...\n");
  delay(2000);

  // Spin test at LOW throttle (1150µs)
  for (int i = 0; i < NUM_ESCS; i++) {
    Serial.print(">>> GPIO ");
    Serial.print(ESC_PINS[i]);
    Serial.println(" — low throttle (1150µs)...");

    ledcWrite(ESC_PINS[i], US_TO_DUTY(1150));
    delay(2000);
    ledcWrite(ESC_PINS[i], US_TO_DUTY(1000));
    Serial.println("    stopped.\n");
    delay(1000);
  }

  for (int i = 0; i < NUM_ESCS; i++) {
    ledcWrite(ESC_PINS[i], US_TO_DUTY(1000));
  }

  Serial.println("=== DONE ===");
  Serial.println("Did all 6 spin at low throttle?");
}

void loop() {
}
