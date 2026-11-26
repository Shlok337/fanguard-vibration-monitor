// FanGuard - vibration-based fan/motor health monitor (predictive maintenance)
//
// An MPU6050 accelerometer is stuck on a fan. FanGuard learns how much a healthy
// fan vibrates, then shows GREEN / YELLOW / RED if the vibration grows
// (unbalanced blade, loose screw, worn bearing) - BEFORE the fan breaks.
//
// Board: ESP32 Dev Module. Libraries: none (MPU6050 is read directly over I2C).

#include <Wire.h>
#include "vibration_logic.h"

// ---------------- Pins & settings ----------------
const int PIN_LED_GREEN  = 25;
const int PIN_LED_YELLOW = 26;
const int PIN_LED_RED    = 27;
const int PIN_BUZZER     = 33;
const int PIN_BUTTON     = 14;     // hold 2 s to re-learn "normal"

const uint8_t MPU_ADDR = 0x68;
const int SAMPLE_HZ = 200;                       // 200 readings per second
const unsigned long SAMPLE_US = 1000000UL / SAMPLE_HZ;
const int WINDOW_SAMPLES = SAMPLE_HZ;            // 1 window = 1 second

VibrationWindow window;
HealthMonitor monitor;
unsigned long nextSampleUs = 0;
unsigned long buttonDownMs = 0;

// ---------------- MPU6050 over I2C ----------------
void mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool mpuBegin() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);                        // WHO_AM_I register
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)1);
  uint8_t id = Wire.read();
  if (id != 0x68 && id != 0x70 && id != 0x72) return false;   // MPU6050 / clones

  mpuWrite(0x6B, 0x00);   // PWR_MGMT_1: wake up (it starts in sleep mode)
  mpuWrite(0x1C, 0x00);   // ACCEL_CONFIG: +-2 g range -> 16384 counts per g
  mpuWrite(0x1A, 0x03);   // CONFIG: built-in low-pass filter ~44 Hz (removes electrical noise)
  return true;
}

// Reads X, Y, Z acceleration in g. Registers 0x3B..0x40, high byte first.
void mpuReadAccel(double &ax, double &ay, double &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)6);
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  ax = x / 16384.0;
  ay = y / 16384.0;
  az = z / 16384.0;
}

// ---------------- Outputs ----------------
void showHealth(Health h) {
  bool blink = (millis() / 250) % 2;
  digitalWrite(PIN_LED_GREEN,  h == Health::NORMAL);
  digitalWrite(PIN_LED_YELLOW, h == Health::WARNING || (h == Health::LEARNING && blink));
  digitalWrite(PIN_LED_RED,    h == Health::FAULT);
  digitalWrite(PIN_BUZZER,     h == Health::FAULT && blink);   // beeping in FAULT
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  Wire.begin(21, 22);
  Wire.setClock(400000);   // fast I2C so 200 readings/s is easy
  if (!mpuBegin()) {
    Serial.println("MPU6050 not found - check wiring (SDA 21, SCL 22, VCC 3V3)");
    while (true) { digitalWrite(PIN_LED_RED, (millis() / 100) % 2); }
  }
  Serial.println("Learning normal vibration for 10 s - keep the fan running normally");
  nextSampleUs = micros();
}

void loop() {
  // 1. Sample at exactly 200 Hz using a timestamp (no delay()).
  if ((long)(micros() - nextSampleUs) >= 0) {
    nextSampleUs += SAMPLE_US;
    double ax, ay, az;
    mpuReadAccel(ax, ay, az);
    window.add(magnitude(ax, ay, az));

    // 2. Every 1 s: compute RMS, update the health state, print for Serial Plotter.
    if (window.count >= WINDOW_SAMPLES) {
      double rms = window.rms();
      window.clear();
      Health h = monitor.update(rms);
      Serial.printf("vibration_mg:%.1f baseline_mg:%.1f ratio:%.2f state:%s\n",
                    rms * 1000, monitor.baseline_g * 1000, monitor.last_ratio, healthName(h));
    }
  }

  // 3. Hold the button 2 s to learn a new "normal" (e.g. after fixing the fan).
  if (digitalRead(PIN_BUTTON) == LOW) {
    if (buttonDownMs == 0) buttonDownMs = millis();
    if (millis() - buttonDownMs > 2000 && monitor.state != Health::LEARNING) {
      monitor.relearn();
      Serial.println("Re-learning normal vibration...");
    }
  } else {
    buttonDownMs = 0;
  }

  showHealth(monitor.state);
}
