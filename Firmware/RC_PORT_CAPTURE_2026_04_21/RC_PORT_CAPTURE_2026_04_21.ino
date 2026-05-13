/*
  RC_PORT_CAPTURE_2026_04_21.ino
  ESP32-S3-DevKitC-1U — ADDRAR IV

  ============================================================
  KNOWN-GOOD SNAPSHOT — DO NOT EDIT
  ============================================================
  Captured: 2026-04-21 (night session, stand test)
  Source:   Firmware/RC_TEST3/RC_TEST3.ino (verified working)

  Verified behavior:
    - All 6 motors respond cleanly to RC throttle + steering
    - Differential drive turns L/R correctly
    - 500ms signal-loss failsafe stops motors when both channels lost
    - 2000ms stuck-pulse failsafe stops motors when TX dies (not field-tested)

  Required wiring (match exactly):
    ESP32 GND  ──→ bus bar ground (CRITICAL, do not skip)
    Receiver VCC red    ──→ bus bar (+), NOT Pi 5V
    Receiver GND brown  ──→ bus bar (−)
    CH1 green signal    ──→ ESP32 GPIO 16
    CH3 blue signal     ──→ ESP32 GPIO 15
    CH5 yellow signal   ──→ ESP32 GPIO 9 (unused here)

  ESC signal pins (LEDC outputs):
    L1=1 (purple), L2=2 (blue), L3=4 (green)
    R3=7 (grey),   R2=6 (white), R1=5 (orange)
    Layout (back of boat L→R): L1 — L2 — L3 — R3 — R2 — R1

  ESCs: unidirectional. 1000µs = stop, 2000µs = full throttle.

  TX (FS-i6X) requirements:
    - Sticks Mode 2 (throttle = left, steering = right)
    - Functions Setup → Aux. Channels → Channel 5 = SwA
    - "Failsafe" menu not available on this firmware version
  ============================================================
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
// Battery Voltage Monitor
// ============================

#define VBAT_PIN        10
#define VBAT_R1         100000.0f  // 100kΩ upper resistor (battery side)
#define VBAT_R2         10000.0f   // 10kΩ lower resistor (GND side)
#define VBAT_DIVIDER    ((VBAT_R1 + VBAT_R2) / VBAT_R2)  // 11.0
#define VBAT_VREF       3.3f
#define VBAT_ADC_MAX    4095.0f
#define VBAT_SAMPLES    8
#define VBAT_INTERVAL   5000

unsigned long lastVbatTime = 0;

float readBatteryVoltage() {
  uint32_t sum = 0;
  for (int i = 0; i < VBAT_SAMPLES; i++) {
    sum += analogRead(VBAT_PIN);
    delay(1);
  }
  float avgAdc = (float)sum / VBAT_SAMPLES;
  float pinV = (avgAdc / VBAT_ADC_MAX) * VBAT_VREF;
  return pinV * VBAT_DIVIDER;
}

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
// State
// ============================

volatile int throttleValue = 0;
volatile unsigned long lastThrottleTime = 0;

unsigned long lastSteeringTime = 0;
unsigned long lastPrintTime = 0;

int _leftUs  = ESC_MIN_US;
int _rightUs = ESC_MIN_US;

// Stuck-pulse failsafe (detects TX off when receiver is in "hold last value" mode)
int _prevThrottle = -1;
int _prevSteering = -1;
unsigned long _throttleChangeTime = 0;
unsigned long _steeringChangeTime = 0;
#define STUCK_TIMEOUT_MS 2000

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
// Core 0: read throttle
// ============================

void receiverTask(void *param) {
  pinMode(CH_THRUST_PIN, INPUT);
  for (;;) {
    int tVal = pulseIn(CH_THRUST_PIN, HIGH, 25000);
    if (tVal >= 900 && tVal <= 2100) {
      throttleValue = tVal;
      lastThrottleTime = millis();
    }
    delay(1);
  }
}

// ============================
// Setup
// ============================

void setup() {
  Serial.begin(115200);
  pinMode(CH_TURN_PIN, INPUT);
  pinMode(VBAT_PIN, INPUT);
  analogReadResolution(12);

  xTaskCreatePinnedToCore(receiverTask, "receiver", 4096, NULL, 1, NULL, 0);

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
  _throttleChangeTime = millis();
  _steeringChangeTime = millis();
  Serial.println("[RC_PORT_CAPTURE 2026-04-21] Ready. RC only, all 6 motors.");
  Serial.println("[FAILSAFE] 500ms signal-loss + 2s stuck-pulse active.");
}

// ============================
// Main Loop (Core 1)
// ============================

void loop() {
  if (millis() - lastVbatTime >= VBAT_INTERVAL) {
    lastVbatTime = millis();
    float vbat = readBatteryVoltage();
    Serial.print("$VBAT:");
    Serial.println(vbat, 2);
  }

  int steering = pulseIn(CH_TURN_PIN, HIGH, 25000);
  int throttle = throttleValue;

  if (steering >= 900 && steering <= 2100) {
    lastSteeringTime = millis();
  }

  // Failsafe: BOTH signals lost for 500ms
  bool steeringLost = (millis() - lastSteeringTime > 500);
  bool throttleLost = (millis() - lastThrottleTime > 500);

  if (steeringLost && throttleLost) {
    _leftUs = ESC_MIN_US;
    _rightUs = ESC_MIN_US;
    if (millis() - lastPrintTime > 500) {
      lastPrintTime = millis();
      Serial.println("SIGNAL LOST — Motors stopped");
    }
    writeAllMotors(_leftUs, _rightUs);
    delay(3);
    return;
  }

  // Stuck-pulse failsafe: detect TX-dead via "hold last value" receiver mode
  if (throttle >= 900 && throttle <= 2100) {
    if (throttle != _prevThrottle) {
      _prevThrottle = throttle;
      _throttleChangeTime = millis();
    }
  }
  if (steering >= 900 && steering <= 2100) {
    if (steering != _prevSteering) {
      _prevSteering = steering;
      _steeringChangeTime = millis();
    }
  }

  bool throttleStuck = (millis() - _throttleChangeTime > STUCK_TIMEOUT_MS);
  bool steeringStuck = (millis() - _steeringChangeTime > STUCK_TIMEOUT_MS);

  if (throttleStuck && steeringStuck) {
    _leftUs = ESC_MIN_US;
    _rightUs = ESC_MIN_US;
    writeAllMotors(_leftUs, _rightUs);
    if (millis() - lastPrintTime > 500) {
      lastPrintTime = millis();
      Serial.println("STUCK PULSE — TX appears dead, motors stopped");
    }
    delay(3);
    return;
  }

  if (steering < 900 || steering > 2100) steering = 1500;
  if (throttle < 900 || throttle > 2100) throttle = ESC_MIN_US;

  int power = throttle - ESC_MIN_US;
  if (power < RC_DEADBAND) power = 0;
  power = constrain(power * 2, 0, 1000);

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
    Serial.print(" | L:"); Serial.print(_leftUs);
    Serial.print(" R:"); Serial.println(_rightUs);
  }

  delay(3);
}
