/*
  ADDRAR_AI_LEDC.ino
  ESP32-S3-DevKitC-1U Motor Controller — ADDRAR IV

  SAME as ADDRAR_AI_motor_controller.ino but uses native LEDC
  instead of ESP32Servo library. This fixes motors not responding
  on certain GPIO pins (ESP32Servo has compatibility issues with
  ESP32-S3 LEDC channel allocation).

  Responsibilities:
    - Arms 6 brushless ESCs on startup (Hobbywing, unidirectional)
    - RC mode: FlySky FS-i6X via PWM (dual-core pulseIn)
    - AI mode: serial commands from Raspberry Pi via USB
    - Mode switch: SWA on FlySky (CH5) toggles RC/AI
    - Battery voltage monitoring with auto-shutdown
    - Signal loss failsafe

  RC control:
    - Left stick up/down = throttle (CH3, GPIO 15)
    - Right stick left/right = steering (CH1, GPIO 16)
    - SWA switch = mode toggle (CH5, GPIO 9)

  AI serial command format (from Pi):
    "COMMAND,STRENGTH\n"
    COMMAND:  FORWARD | STEER_LEFT | STEER_RIGHT | STOP | REVERSE
    STRENGTH: 0.000 – 1.000

  ESC range: 1000µs = stop, 2000µs = full throttle (all forward-only)
*/

// ============================
// Pin Configuration
// ============================

// Left side motors — outside → inside
#define PIN_L1  1    // purple — left outside
#define PIN_L2  2    // blue   — left middle
#define PIN_L3  4    // green  — left inner

// Right side motors — outside → inside
#define PIN_R1  5    // orange — right outside
#define PIN_R2  6    // white  — right middle
#define PIN_R3  7    // grey   — right inner

const int ESC_PINS[] = {PIN_L1, PIN_L2, PIN_L3, PIN_R1, PIN_R2, PIN_R3};
const int NUM_ESCS = 6;

// RC PWM input pins (from receiver)
#define CH_THRUST_PIN  15   // throttle — receiver CH3 (blue wire)
#define CH_TURN_PIN    16   // steering — receiver CH1 (green wire)
#define CH_MODE_PIN     9   // mode switch — receiver CH5 (yellow wire)

// Battery voltage monitor
#define VBAT_PIN         10
#define VBAT_R1         100000.0f   // 100kΩ upper resistor
#define VBAT_R2          10000.0f   // 10kΩ lower resistor
#define VBAT_DIVIDER     ((VBAT_R1 + VBAT_R2) / VBAT_R2)  // 11.0
#define VBAT_CAL         1.0361f  // calibration tuned vs multimeter @ 22.67V
#define VBAT_INTERVAL    5000
#define VBAT_SHUTDOWN_CELL  3.3f  // auto-shutdown threshold per cell
#define VBAT_NUM_CELLS   6        // 6S main battery

// ============================
// ESC Parameters
// ============================

#define ESC_MIN_US   1000    // Stopped
#define ESC_MAX_US   2000    // Full throttle
#define ESC_ARM_MS   4000    // Hold min throttle to arm

// LEDC PWM config — 50Hz, 14-bit resolution
// 50Hz = 20ms period. 14-bit = 16384 ticks per period.
// 1 tick = 20000µs / 16384 = ~1.22µs
#define LEDC_FREQ      50
#define LEDC_BITS      14
#define LEDC_MAX_DUTY  16384

// Convert microseconds to LEDC duty ticks
// duty = us * LEDC_MAX_DUTY / 20000
#define US_TO_DUTY(us) ((uint32_t)((us) * LEDC_MAX_DUTY / 20000))

// AI mode safety cap (0.0–1.0)
#define AI_MAX_THROTTLE  0.65f

// RC deadband
#define RC_DEADBAND  30

// ============================
// State — shared between cores
// ============================

volatile int throttleValue = 0;
volatile unsigned long lastThrottleTime = 0;
volatile int modeValue = 0;
volatile unsigned long lastModeTime = 0;

unsigned long lastSteeringTime = 0;
unsigned long lastPrintTime = 0;
unsigned long lastVbatTime = 0;

int _leftUs  = ESC_MIN_US;
int _rightUs = ESC_MIN_US;

bool _rcMode = false;  // default to AI — CH5 not yet wired to GPIO 9
bool _shutdown = false;
int  _lowVoltCount = 0;

String _serialBuf = "";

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
// Core 0 Task: reads throttle + mode switch
// ============================

void receiverTask(void *param) {
  pinMode(CH_THRUST_PIN, INPUT);
  pinMode(CH_MODE_PIN, INPUT);
  for (;;) {
    // Read throttle
    int tVal = pulseIn(CH_THRUST_PIN, HIGH, 25000);
    if (tVal >= 900 && tVal <= 2100) {
      throttleValue = tVal;
      lastThrottleTime = millis();
    }

    // Read mode switch (CH5 / SWA)
    int mVal = pulseIn(CH_MODE_PIN, HIGH, 25000);
    if (mVal >= 900 && mVal <= 2100) {
      modeValue = mVal;
      lastModeTime = millis();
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
  analogReadResolution(12);
  analogSetPinAttenuation(VBAT_PIN, ADC_11db);

  // Launch receiver reading on core 0
  xTaskCreatePinnedToCore(receiverTask, "receiver", 4096, NULL, 1, NULL, 0);

  // Attach all 6 ESC pins using native LEDC
  for (int i = 0; i < NUM_ESCS; i++) {
    bool ok = ledcAttach(ESC_PINS[i], LEDC_FREQ, LEDC_BITS);
    Serial.print("[LEDC] Pin ");
    Serial.print(ESC_PINS[i]);
    Serial.println(ok ? " — attached OK" : " — ATTACH FAILED");
  }

  // Arm ESCs: hold minimum throttle
  Serial.println("[ESC] Arming...");
  writeAllMotors(ESC_MIN_US, ESC_MIN_US);
  delay(ESC_ARM_MS);
  Serial.println("[ESC] Armed.");

  stopAllMotors();

  Serial.println("[ADDRAR] ESP32-S3 ready (LEDC). SWA down=RC, SWA up=AI.");
}

// ============================
// Main Loop (Core 1)
// ============================

void loop() {
  // Check battery voltage periodically
  // DISABLED — voltage divider not connected, floating pin triggers false shutdown
  // if (millis() - lastVbatTime >= VBAT_INTERVAL) {
  //   lastVbatTime = millis();
  //   checkBattery();
  // }

  // If shutdown triggered, kill everything
  if (_shutdown) {
    stopAllMotors();
    if (millis() - lastPrintTime > 5000) {
      lastPrintTime = millis();
      Serial.println("$SHUTDOWN");
      Serial.println("!!!!! AUTO-SHUTDOWN — BATTERY TOO LOW !!!!!");
    }
    delay(1000);
    return;
  }

  // Determine mode from CH5 (SWA)
  // SWA down (~2000µs) = RC, SWA up (~1000µs) = AI
  // Default to RC if no mode signal
  if (millis() - lastModeTime < 500 && modeValue > 0) {
    _rcMode = (modeValue > 1500);
  }

  if (_rcMode) {
    handleRC();
  } else {
    handleSerial();
  }

  writeAllMotors(_leftUs, _rightUs);

  if (!_rcMode) delay(20);
}

// ============================
// RC Mode
// ============================

void handleRC() {
  // Read steering on core 1
  int steering = pulseIn(CH_TURN_PIN, HIGH, 25000);
  int throttle = throttleValue;

  // Track last valid steering time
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
    return;
  }

  // Use safe defaults if current read is bad
  if (steering < 900 || steering > 2100) steering = 1500;
  if (throttle < 900 || throttle > 2100) throttle = ESC_MIN_US;

  // Throttle: 1000 = stop, 2000 = full
  int power = throttle - ESC_MIN_US;
  if (power < RC_DEADBAND) power = 0;

  // Steering: 1500 = center
  int turn = steering - 1500;
  if (abs(turn) < RC_DEADBAND) turn = 0;

  // Differential mixing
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

  if (millis() - lastPrintTime > 100) {
    lastPrintTime = millis();
    Serial.print(_rcMode ? "[RC] " : "[AI] ");
    Serial.print("ST:"); Serial.print(steering);
    Serial.print(" TH:"); Serial.print(throttle);
    Serial.print(" | L:"); Serial.print(_leftUs);
    Serial.print(" R:"); Serial.println(_rightUs);
  }

  delay(3);
}

// ============================
// AI Mode (Serial from Pi)
// ============================

void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (_serialBuf.length() > 0) {
        parseCommand(_serialBuf);
        _serialBuf = "";
      }
    } else {
      _serialBuf += c;
    }
  }
}

void parseCommand(String pkt) {
  pkt.trim();
  int comma = pkt.indexOf(',');
  if (comma < 0) return;

  String cmd      = pkt.substring(0, comma);
  float  strength = pkt.substring(comma + 1).toFloat();
  strength = constrain(strength, 0.0f, 1.0f) * AI_MAX_THROTTLE;

  int fullUs    = (int)(ESC_MIN_US + strength * (ESC_MAX_US - ESC_MIN_US));
  int reducedUs = (int)(ESC_MIN_US + (strength * 0.45f) * (ESC_MAX_US - ESC_MIN_US));

  if (cmd == "FORWARD") {
    _leftUs  = fullUs;
    _rightUs = fullUs;
  } else if (cmd == "STEER_LEFT") {
    _leftUs  = reducedUs;
    _rightUs = fullUs;
  } else if (cmd == "STEER_RIGHT") {
    _leftUs  = fullUs;
    _rightUs = reducedUs;
  } else if (cmd == "STOP") {
    _leftUs  = ESC_MIN_US;
    _rightUs = ESC_MIN_US;
  } else if (cmd == "REVERSE") {
    _leftUs  = ESC_MIN_US;
    _rightUs = ESC_MIN_US;
  }
}

// ============================
// Battery Voltage
// ============================

void checkBattery() {
  long sum = 0;
  for (int i = 0; i < 16; i++) {
    sum += analogRead(VBAT_PIN);
    delay(2);
  }
  float raw  = sum / 16.0f;
  float vAdc = (raw / 4095.0f) * 3.3f;
  float vBat = vAdc * VBAT_DIVIDER * VBAT_CAL;
  float vCell = vBat / VBAT_NUM_CELLS;

  // Auto-shutdown: 5 consecutive low readings
  if (vCell < VBAT_SHUTDOWN_CELL && vCell > 0.5f) {
    _lowVoltCount++;
    if (_lowVoltCount >= 5) {
      _shutdown = true;
    }
  } else {
    _lowVoltCount = 0;
  }

  // Battery percentage
  int percent;
  if (vCell >= 4.2) percent = 100;
  else if (vCell >= 3.8) percent = 50 + (vCell - 3.8) * 125;
  else if (vCell >= 3.5) percent = 20 + (vCell - 3.5) * 100;
  else if (vCell >= 3.0) percent = (vCell - 3.0) * 40;
  else percent = 0;
  percent = constrain(percent, 0, 100);

  // Determine alarm level
  String alarm   = "NOMINAL";
  String warning = "";
  if (vCell < 3.0) {
    alarm   = "CRITICAL";
    warning = " !!!!! CRITICAL — BATTERY DEAD !!!!!";
  } else if (vCell < 3.3) {
    alarm   = "DANGER";
    warning = " **** DANGER — LAND IMMEDIATELY ****";
  } else if (vCell < 3.5) {
    alarm   = "LOW";
    warning = " *** LOW — HEAD BACK NOW ***";
  } else if (vCell < 3.6) {
    alarm   = "WARNING";
    warning = " ** WARNING — Getting low **";
  } else if (vCell < 3.7) {
    alarm   = "NOTICE";
    warning = " * NOTICE — Below nominal *";
  }

  // Send structured data to Pi (machine-readable)
  Serial.print("$VBAT:");
  Serial.println(vBat, 2);
  Serial.print("$VCELL:");
  Serial.println(vCell, 2);
  Serial.print("$BATT_PCT:");
  Serial.println(percent);
  Serial.print("$ALARM:");
  Serial.println(alarm);

  // Human-readable log
  Serial.print("PACK:");
  Serial.print(vBat, 2);
  Serial.print("V | CELL:");
  Serial.print(vCell, 2);
  Serial.print("V | ");
  Serial.print(percent);
  Serial.print("%");
  Serial.println(warning);
}
