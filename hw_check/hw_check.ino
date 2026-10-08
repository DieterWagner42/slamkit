/*
 * hw_check — Inbetriebnahme Teensy 4.1 im Mähroboter, OHNE etwas zu schalten.
 *
 * Alle Pins bleiben Eingänge, der DAC wird nicht beschrieben, keine Motoren.
 * Ausgabe jede Sekunde über USB-Seriell:
 *   - I2C-Scan auf Wire (18/19), Wire1 (16/17), Wire2 (24/25)
 *   - AS5600 links/rechts: Rohwinkel, Magnetstatus, Zählerstand (von Hand am Rad drehen!)
 *   - INA3221 Kanal 1 (Ladung) und 3 (Akku): Spannung, Strom
 *   - Ethernet-Link (Kabel zum Orange Pi gesteckt?)
 *   - Lichtschranke (Pin 5): Pegel und Pulse
 */

#include <Wire.h>
#include <QNEthernet.h>
#include <Adafruit_INA3221.h>

namespace qn = qindesign::network;

const int LSR_PIN = 5;
const uint8_t AS5600 = 0x36;

Adafruit_INA3221 ina;
bool inaOk = false;
volatile uint32_t lsrPulses = 0;
void lsrIsr() { lsrPulses++; }

struct Enc { TwoWire* bus; const char* name; int16_t last = -1; int32_t count = 0; };
Enc encs[2] = {{&Wire1, "links "}, {&Wire2, "rechts"}};

bool readReg(TwoWire* b, uint8_t reg, uint8_t* buf, uint8_t n) {
  b->beginTransmission(AS5600);
  b->write(reg);
  if (b->endTransmission(false) != 0) return false;
  if (b->requestFrom(AS5600, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = b->read();
  return true;
}

void scan(TwoWire* b, const char* name) {
  Serial.printf("  %s:", name);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    b->beginTransmission(a);
    if (b->endTransmission() == 0) {
      const char* what = a == 0x36 ? "AS5600" : a == 0x40 ? "INA3221" : (a >= 0x60 && a <= 0x67) ? "MCP4728" : "?";
      Serial.printf(" 0x%02X(%s)", a, what);
      found++;
    }
  }
  if (!found) Serial.print(" – nichts gefunden");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  pinMode(LSR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LSR_PIN), lsrIsr, FALLING);
  Wire.begin();  Wire.setClock(400000);
  Wire1.begin(); Wire1.setClock(400000);
  Wire2.begin(); Wire2.setClock(400000);
  inaOk = ina.begin(0x40, &Wire);
  if (inaOk) { ina.setShuntResistance(0, 0.1f); ina.setShuntResistance(2, 0.1f); }
  qn::Ethernet.begin(IPAddress(10, 42, 0, 2), IPAddress(255, 255, 255, 0), IPAddress(10, 42, 0, 1));
  Serial.println("\n=== hw_check (schaltet nichts) ===");
}

void loop() {
  // Encoder schnell mitzählen, damit Drehen von Hand sichtbar wird
  for (auto& e : encs) {
    uint8_t b[2];
    if (readReg(e.bus, 0x0C, b, 2)) {
      int16_t raw = ((b[0] & 0x0F) << 8) | b[1];
      if (e.last >= 0) {
        int16_t d = raw - e.last;
        if (d > 2048) d -= 4096;
        if (d < -2048) d += 4096;
        e.count += d;
      }
      e.last = raw;
    }
  }
  static elapsedMillis t;
  if (t < 1000) return;
  t = 0;

  Serial.println("\n--- I2C");
  scan(&Wire, "Wire  (18/19)");
  scan(&Wire1, "Wire1 (16/17)");
  scan(&Wire2, "Wire2 (24/25)");

  Serial.println("--- AS5600");
  for (auto& e : encs) {
    uint8_t st;
    if (!readReg(e.bus, 0x0B, &st, 1)) { Serial.printf("  %s: keine Antwort\n", e.name); continue; }
    Serial.printf("  %s: Winkel %4d  Magnet %s%s%s  Zähler %ld (%.3f Radumdr.)\n", e.name, e.last,
                  (st & 0x20) ? "ok" : "FEHLT", (st & 0x10) ? " zu schwach" : "", (st & 0x08) ? " zu stark" : "",
                  (long)e.count, e.count / 300000.0);
  }

  Serial.println("--- INA3221");
  if (inaOk) {
    Serial.printf("  Kanal 1 Ladung: %.2f V  %.3f A\n", ina.getBusVoltage(0), ina.getCurrentAmps(0));
    Serial.printf("  Kanal 3 Akku:   %.2f V  %.3f A\n", ina.getBusVoltage(2), ina.getCurrentAmps(2));
  } else {
    Serial.println("  nicht gefunden (Wire, 0x40)");
  }

  Serial.printf("--- Ethernet: Link %s\n", qn::Ethernet.linkState() ? "JA (Kabel gesteckt)" : "nein");
  Serial.printf("--- Lichtschranke Pin %d: Pegel %d, Pulse %lu\n", LSR_PIN, digitalRead(LSR_PIN), (unsigned long)lsrPulses);
}
