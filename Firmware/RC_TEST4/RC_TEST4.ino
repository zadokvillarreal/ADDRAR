/*
  RC_TEST4.ino
  ESP32-S3-DevKitC-1U — ADDRAR IV

  RC-only test firmware using HARDWARE INTERRUPTS (not pulseIn).
  All 6 motors, native LEDC. No mode switch, no AI, no battery monitor.

  Use this if RC_TEST3 produces random/garbage motor behavior —
  pulseIn on core 1 can miss pulses under load, ISR reads are clean.

  Throttle: CH3 → GPIO 15 (blue wire)
  Steering: CH1 → GPIO 16 (green wire)

  ESC range: 1000µs = stop, 2000µs = full (unidirectional)
  Motor layout (back of boat, L→R):
    L1(1) — L2(2) — L3(4) — R3(7) — R2(6) — R1(5)
*/

// ============================
// Pin Configuration
// ============================

#define PIN_L1  1
#define PIN_L2  2
#define PIN_L3  4
#define PIN_R1  5
#define PIN_R2  6
#define PIN_R3  7

const int ESC_PINS[] = {PIN_L1, PIN_L2, PIN_L3, PIN_R1, PIN_R2, PIN_R3};
const int NUM_ESCS = 6;

#define CH_THRUST_PIN  15
#define CH_TURN_PIN    16

// ============================
// ESC Parameters
// ============================

#define ESC_MIN_US   1000
#define ESC_MAX_US   2000
#define ESC_ARM_MS   4000
#define RC_DEADBAND  30

// ============================
// LEDC Config — 50Hz, 14-bit
// ============================

#define LEDC_FREQ      50
#define LEDC_BITS      14
#define LEDC_MAX_DUTY  16384
#define US_TO_DUTY(us) ((uint32_t)((us) * LEDC_MAX_DUTY / 20000))

// ============================
// Interrupt-based RC reading
// ============================

struct RcChannel {
  volatile unsigned long riseTime;
  volatile int pulseWidth;
  volatile unsigned long lastUpdate;
};

RcChannel chThrust;
RcChannel chTurn;

void IRAM_ATTR isrThrust() {
  if (digitalRead(CH_THRUST_PIN) == HIGH) {
    chThrust.riseTime = micros();
  } else {
    int pw = (int)(micros() - chThrust.riseTime);
    if (pw >= 900 && pw <= 2100) {
      chThrust.pulseWidth = pw;
      chThrust.lastUpdate = micros();
    }
  }
}

void IRAM_ATTR isrTurn() {
  if (digitalRead(CH_TURN_PIN) == HIGH) {
    chTurn.riseTime = micros();
  } else {
    int pw = (int)(micros() - chTurn.riseTime);
    if (pw >= 900 && pw <= 2100) {
      chTurn.pulseWidth = pw;
      chTurn.lastUpdate = micros();
    }
  }
}

// ============================
// State
// ============================

unsigned long lastPrintTime = 0;
int _leftUs  = ESC_MIN_US;
int _rightUs = ESC_MIN_US;

// ============================
// LEDC Motor Control
// ============================

void escWrite(int pin, int us) {
  us = constrain(us, 800, 2200);
  ledcWrite(pin, US_TO_DUTY(us));
}

void writeAllMotors(int leftUs, int rightUs) {
  escWrite(PIN_L1, leftUs);
  escWrite(PIN_L2, leftUs);
  escWrite(PIN_L3, leftUs);
  escWrite(PIN_R1, rightUs);
  escWrite(PIN_R2, rightUs);
  escWrite(PIN_R3, rightUs);
}

void stopAllMotors() {
  _leftUs = ESC_MIN_US;
  _rightUs = ESC_MIN_US;
  writeAllMotors(ESC_MIN_US, ESC_MIN_US);
}

// ============================
// Setup
// ============================

void setup() {
  Serial.begin(115200);

  pinMode(CH_THRUST_PIN, INPUT);
  pinMode(CH_TURN_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(CH_THRUST_PIN), isrThrust, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH_TURN_PIN),   isrTurn,   CHANGE);

  for (int i = 0; i < NUM_ESCS; i++) {
    bool ok = ledcAttach(ESC_PINS[i], LEDC_FREQ, LEDC_BITS);
    Serial.print("[LEDC] Pin ");
    Serial.print(ESC_PINS[i]);
    Serial.println(ok ? " — attached OK" : " — ATTACH FAILED");
  }

  Serial.println("[ESC] Arming...");
  writeAllMotors(ESC_MIN_US, ESC_MIN_US);
  delay(ESC_ARM_MS);
  Serial.println("[ESC] Armed.");

  stopAllMotors();
  Serial.println("[RC_TEST4] Ready. Interrupt-based RC, all 6 motors, no mode switch.");
}

// ============================
// Main Loop
// ============================

void loop() {
  int steering = chTurn.pulseWidth;
  int throttle = chThrust.pulseWidth;
  unsigned long steeringAge = micros() - chTurn.lastUpdate;
  unsigned long throttleAge = micros() - chThrust.lastUpdate;

  // Failsafe: BOTH signals lost for 500ms
  bool steeringLost = (steeringAge > 500000UL || steering == 0);
  bool throttleLost = (throttleAge > 500000UL || throttle == 0);

  if (steeringLost && throttleLost) {
    _leftUs = ESC_MIN_US;
    _rightUs = ESC_MIN_US;
    writeAllMotors(_leftUs, _rightUs);
    if (millis() - lastPrintTime > 500) {
      lastPrintTime = millis();
      Serial.println("SIGNAL LOST — Motors stopped");
    }
    delay(3);
    return;
  }

  // Use safe defaults for a missing single channel
  if (steeringLost || steering == 0) steering = 1500;
  if (throttleLost || throttle == 0) throttle = ESC_MIN_US;

  int power = throttle - ESC_MIN_US;
  if (power < RC_DEADBAND) power = 0;

  int turn = steering - 1500;
  if (abs(turn) < RC_DEADBAND) turn = 0;

  int leftPower  = power;
  int rightPower = power;

  if (turn > 0) {
    rightPower = power - (turn * power / 500);
  } else if (turn < 0) {
    leftPower = power - ((-turn) * power / 500);
  }

  leftPower  = constrain(leftPower, 0, 1000);
  rightPower = constrain(rightPower, 0, 1000);

  _leftUs  = ESC_MIN_US + leftPower;
  _rightUs = ESC_MIN_US + rightPower;

  writeAllMotors(_leftUs, _rightUs);

  if (millis() - lastPrintTime > 100) {
    lastPrintTime = millis();
    Serial.print("[RC] ST:"); Serial.print(steering);
    Serial.print(" TH:"); Serial.print(throttle);
    Serial.print(" | ageST:"); Serial.print(steeringAge / 1000);
    Serial.print("ms ageTH:"); Serial.print(throttleAge / 1000);
    Serial.print("ms | L:"); Serial.print(_leftUs);
    Serial.print(" R:"); Serial.println(_rightUs);
  }

  delay(3);
}
