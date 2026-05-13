/*
  RC_DIAG.ino
  ESP32-S3-DevKitC-1U — ADDRAR IV

  Pure receiver diagnostic — reads CH1, CH3, CH5 simultaneously
  via hardware interrupts and prints pulse width + age every 200ms.

  NO motor output. Safe to run with ESCs powered (they'll beep — ignore).

  Wiring:
    CH3 throttle (blue)   → GPIO 15
    CH1 steering (green)  → GPIO 16
    CH5 mode (yellow)     → GPIO 9
    Receiver GND          → ESP32 GND (must share ground)
*/

#define CH_THRUST_PIN  15   // CH3
#define CH_TURN_PIN    16   // CH1
#define CH_MODE_PIN    9    // CH5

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
    if (pw >= 800 && pw <= 2200) {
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
    if (pw >= 800 && pw <= 2200) {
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
    if (pw >= 800 && pw <= 2200) {
      chMode.pulseWidth = pw;
      chMode.lastUpdate = micros();
    }
  }
}

unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(CH_THRUST_PIN, INPUT);
  pinMode(CH_TURN_PIN, INPUT);
  pinMode(CH_MODE_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(CH_THRUST_PIN), isrThrust, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH_TURN_PIN),   isrTurn,   CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH_MODE_PIN),   isrMode,   CHANGE);

  Serial.println();
  Serial.println("========================================");
  Serial.println("  RC_DIAG — ADDRAR IV receiver check");
  Serial.println("========================================");
  Serial.println("  CH3 (throttle) → GPIO 15");
  Serial.println("  CH1 (steering) → GPIO 16");
  Serial.println("  CH5 (mode)     → GPIO 9");
  Serial.println();
  Serial.println("  Expected with remote ON, sticks neutral:");
  Serial.println("    CH1 ~ 1500    CH3 ~ 1000    CH5 = switch pos");
  Serial.println();
  Serial.println("  age = ms since last pulse edge.");
  Serial.println("  If age climbs past 500ms: no signal on that channel.");
  Serial.println("========================================");
  Serial.println();
}

void loop() {
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();

    unsigned long now = micros();
    unsigned long ageT = (now - chThrust.lastUpdate) / 1000;
    unsigned long ageS = (now - chTurn.lastUpdate)   / 1000;
    unsigned long ageM = (now - chMode.lastUpdate)   / 1000;

    Serial.print("CH1(ST):");  Serial.print(chTurn.pulseWidth);
    Serial.print(" age:");     Serial.print(ageS); Serial.print("ms");

    Serial.print(" | CH3(TH):"); Serial.print(chThrust.pulseWidth);
    Serial.print(" age:");       Serial.print(ageT); Serial.print("ms");

    Serial.print(" | CH5(MD):"); Serial.print(chMode.pulseWidth);
    Serial.print(" age:");       Serial.print(ageM); Serial.println("ms");
  }
}
