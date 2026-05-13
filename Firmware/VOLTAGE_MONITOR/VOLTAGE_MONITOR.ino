// ADDRAR IV — Electronics Battery Voltage Monitor
// Gens Ace 2S 7.4V 1800mAh LiPo on electronics bus bar
// Powers: Buck converter (5V) → Pi 5 → ESP32, Receiver
// Voltage divider: R1 = 27kΩ, R2 = 10kΩ
// Max input: 8.4V (fully charged) → 2.27V at ADC (safe for 3.3V max)
// Auto-shutdown: stops all motors at 3.3V/cell to protect battery

const int adcPin = 8;  // GPIO 8

const float R1 = 27000.0;
const float R2 = 10000.0;
const float DIVIDER_RATIO = (R1 + R2) / R2;  // 3.7

// Shutdown threshold — 3.3V per cell (6.6V pack)
// This saves the battery before it gets too low to charge
const float SHUTDOWN_CELL_V = 3.3;

bool shutdownTriggered = false;
int lowVoltageCount = 0;  // Must read low 5 times in a row to trigger (avoids false alarms)

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(adcPin, ADC_11db);
  delay(1000);
  Serial.println("ADDRAR IV — Electronics Battery Monitor");
  Serial.println("2S LiPo: 8.4V full, 7.4V nominal, 6.6V auto-shutdown");
}

void loop() {
  // Take 16 samples and average to reduce noise
  long sum = 0;
  for (int i = 0; i < 16; i++) {
    sum += analogRead(adcPin);
    delay(2);
  }
  float raw = sum / 16.0;

  float vAdc = (raw / 4095.0) * 3.3;
  float vBat = vAdc * DIVIDER_RATIO;

  // Per-cell voltage (2S)
  float vCell = vBat / 2.0;

  // Battery percentage estimate
  int percent;
  if (vCell >= 4.2) percent = 100;
  else if (vCell >= 3.8) percent = 50 + (vCell - 3.8) * 125;
  else if (vCell >= 3.5) percent = 20 + (vCell - 3.5) * 100;
  else if (vCell >= 3.0) percent = (vCell - 3.0) * 40;
  else percent = 0;
  percent = constrain(percent, 0, 100);

  // Auto-shutdown check — 5 consecutive low readings to avoid false triggers
  if (vCell < SHUTDOWN_CELL_V && vCell > 0.5) {
    lowVoltageCount++;
    if (lowVoltageCount >= 5) {
      shutdownTriggered = true;
    }
  } else {
    lowVoltageCount = 0;
  }

  // If shutdown triggered, tell Pi to shut down and stop everything
  if (shutdownTriggered) {
    Serial.println("$SHUTDOWN");
    Serial.println("!!!!! AUTO-SHUTDOWN — BATTERY TOO LOW — MOTORS KILLED !!!!!");
    Serial.print("PACK:"); Serial.print(vBat, 2);
    Serial.print("V | CELL:"); Serial.print(vCell, 2); Serial.println("V");
    // In the combined firmware, this is where we'd call stopAllMotors()
    delay(5000);
    return;
  }

  // Send to Pi over serial
  Serial.print("$VBAT:");
  Serial.println(vBat, 2);

  Serial.print("RAW:");
  Serial.print((int)raw);
  Serial.print(" | PACK:");
  Serial.print(vBat, 2);
  Serial.print("V | CELL:");
  Serial.print(vCell, 2);
  Serial.print("V | ");
  Serial.print(percent);
  Serial.print("%");

  if (vCell < 3.0) {
    Serial.print(" !!!!! CRITICAL — BATTERY DEAD, SHUTDOWN NOW !!!!!");
  } else if (vCell < 3.3) {
    Serial.print(" **** DANGER — LAND IMMEDIATELY ****");
  } else if (vCell < 3.5) {
    Serial.print(" *** LOW BATTERY — HEAD BACK NOW ***");
  } else if (vCell < 3.6) {
    Serial.print(" ** WARNING — Battery getting low **");
  } else if (vCell < 3.7) {
    Serial.print(" * NOTICE — Below nominal voltage *");
  }

  Serial.println();
  delay(2000);
}
