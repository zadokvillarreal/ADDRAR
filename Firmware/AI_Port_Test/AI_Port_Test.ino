/*
  ADDRAR_AI_LEDC.ino
  ESP32-S3-DevKitC-1U Motor Controller — ADDRAR IV

  Uses native LEDC for ESC output and interrupt-based PWM reading
  for all RC receiver channels (no pulseIn, no dual-core hack).

  Responsibilities:
    - Arms 6 brushless ESCs on startup (Hobbywing, unidirectional)
    - RC mode: FlySky FS-i6X via PWM (interrupt-based reading)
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
// Bumped 0.40 → 0.55 — AI needs more authority than manual envelope to overcome
// drag on a catamaran hull. Manual stays at 40% by user discipline; this only
// caps the AI side of the firmware.
#define AI_MAX_THROTTLE  0.55f

// RC deadband
#define RC_DEADBAND  30

// ============================
// Interrupt-based RC channel reading
// ============================

struct RcChannel {
  volatile unsigned long riseTime;
  volatile int pulseWidth;
  volatile unsigned long lastUpdate;
};

RcChannel chThrust;
RcChannel chTurn;
RcChannel chMode;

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

void IRAM_ATTR isrMode() {
  if (digitalRead(CH_MODE_PIN) == HIGH) {
    chMode.riseTime = micros();
  } else {
    int pw = (int)(micros() - chMode.riseTime);
    if (pw >= 900 && pw <= 2100) {
      chMode.pulseWidth = pw;
      chMode.lastUpdate = micros();
    }
  }
}

// ============================
// State
// ============================

unsigned long lastPrintTime = 0;
unsigned long lastVbatTime = 0;

int _leftUs  = ESC_MIN_US;
int _rightUs = ESC_MIN_US;

bool _rcMode = true;  // default to RC
bool _shutdown = false;
int  _lowVoltCount = 0;

String _serialBuf = "";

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
// Setup
// ============================

void setup() {
  Serial.begin(115200);

  // RC input pins + interrupts
  pinMode(CH_THRUST_PIN, INPUT);
  pinMode(CH_TURN_PIN, INPUT);
  pinMode(CH_MODE_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(CH_THRUST_PIN), isrThrust, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH_TURN_PIN),   isrTurn,   CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH_MODE_PIN),   isrMode,   CHANGE);

  // Battery ADC
  analogReadResolution(12);
  analogSetPinAttenuation(VBAT_PIN, ADC_11db);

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

  _throttleChangeTime = millis();
  _steeringChangeTime = millis();

  Serial.println("[ADDRAR] ESP32-S3 ready (LEDC + ISR). SWA down=RC, SWA up=AI.");
  Serial.println("[ADDRAR] Stuck-pulse failsafe: 2s on BOTH channels = TX dead.");
}

// ============================
// Main Loop
// ============================

void loop() {
  // Check battery voltage periodically
  if (millis() - lastVbatTime >= VBAT_INTERVAL) {
    lastVbatTime = millis();
    checkBattery();
  }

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

  // Determine mode from CH5 (SWA) with hysteresis to prevent flicker
  // > 1600µs → RC mode, < 1400µs → AI mode, in between → keep previous
  // Default to RC if no mode signal (chMode never updated)
  if (micros() - chMode.lastUpdate < 500000UL && chMode.pulseWidth > 0) {
    if (chMode.pulseWidth > 1600) {
      _rcMode = true;
    } else if (chMode.pulseWidth < 1400) {
      _rcMode = false;
    }
    // else: pulseWidth in 1400–1600 dead zone → keep previous _rcMode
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
  int steering = chTurn.pulseWidth;
  int throttle = chThrust.pulseWidth;
  unsigned long steeringAge = micros() - chTurn.lastUpdate;
  unsigned long throttleAge = micros() - chThrust.lastUpdate;

  // Failsafe: BOTH signals lost for 500ms (500000µs)
  bool steeringLost = (steeringAge > 500000UL || steering == 0);
  bool throttleLost = (throttleAge > 500000UL || throttle == 0);

  if (steeringLost && throttleLost) {
    _leftUs = ESC_MIN_US;
    _rightUs = ESC_MIN_US;
    if (millis() - lastPrintTime > 500) {
      lastPrintTime = millis();
      Serial.println("SIGNAL LOST — Motors stopped");
    }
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
    if (millis() - lastPrintTime > 500) {
      lastPrintTime = millis();
      Serial.println("STUCK PULSE — TX appears dead, motors stopped");
    }
    return;
  }

  // Use safe defaults if channel has no recent data
  if (steeringLost || steering == 0) steering = 1500;
  if (throttleLost || throttle == 0) throttle = ESC_MIN_US;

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
    Serial.print(" MODE:"); Serial.print(chMode.pulseWidth);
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
  // Gentle turn: slow side at 30% of fast (was 45%) — sharper than before
  int reducedUs = (int)(ESC_MIN_US + (strength * 0.30f) * (ESC_MAX_US - ESC_MIN_US));

  if (cmd == "FORWARD") {
    _leftUs  = fullUs;
    _rightUs = fullUs;
  } else if (cmd == "STEER_LEFT") {
    _leftUs  = reducedUs;
    _rightUs = fullUs;
  } else if (cmd == "STEER_RIGHT") {
    _leftUs  = fullUs;
    _rightUs = reducedUs;
  } else if (cmd == "TURN_HARD_LEFT") {
    // Hard pivot without reverse: slow side fully off (idle props = drag brake)
    _leftUs  = ESC_MIN_US;
    _rightUs = fullUs;
  } else if (cmd == "TURN_HARD_RIGHT") {
    _leftUs  = fullUs;
    _rightUs = ESC_MIN_US;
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
