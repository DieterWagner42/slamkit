/*
 * i2c_diag — Fehlersuche für einen AS5600 an Wire1 (Pin 16 = SCL1, Pin 17 = SDA1).
 * Schaltet keine Ausgänge außer kurzzeitig die beiden I2C-Leitungen (Software-I2C, Open-Drain).
 *
 * 1. Ruhepegel von Pin 16/17 ohne internen Pull-up: HIGH = externe Pull-ups vorhanden.
 * 2. Software-I2C-Scan (ca. 50 kHz) in beiden Belegungen: 16=SCL/17=SDA und vertauscht.
 * 3. Hardware-Wire1 mit 100 kHz.
 */

#include <Wire.h>

int sdaPin, sclPin;

// Open-Drain: LOW = Ausgang LOW, HIGH = loslassen (Eingang, Pull-up zieht hoch)
void lineLow(int p)  { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
void lineRel(int p)  { pinMode(p, INPUT_PULLUP); }
void dly() { delayMicroseconds(10); }

void start() { lineRel(sdaPin); lineRel(sclPin); dly(); lineLow(sdaPin); dly(); lineLow(sclPin); dly(); }
void stop()  { lineLow(sdaPin); dly(); lineRel(sclPin); dly(); lineRel(sdaPin); dly(); }
bool writeByte(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    if (b & (1 << i)) lineRel(sdaPin); else lineLow(sdaPin);
    dly(); lineRel(sclPin); dly(); lineLow(sclPin);
  }
  lineRel(sdaPin); dly(); lineRel(sclPin); dly();
  bool ack = digitalRead(sdaPin) == LOW;
  lineLow(sclPin); dly();
  return ack;
}

void softScan(int sda, int scl) {
  sdaPin = sda; sclPin = scl;
  Serial.printf("  Software-Scan SDA=%d SCL=%d:", sda, scl);
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    start();
    bool ack = writeByte(a << 1);
    stop();
    if (ack) { Serial.printf(" 0x%02X", a); n++; }
  }
  Serial.println(n ? "" : " nichts");
  lineRel(sda); lineRel(scl);
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
}

void loop() {
  Serial.println("\n=== i2c_diag (Wire1: Pin 16 = SCL1, Pin 17 = SDA1) ===");
  pinMode(16, INPUT); pinMode(17, INPUT);
  delay(5);
  int l16 = digitalRead(16), l17 = digitalRead(17);
  Serial.printf("  Ruhepegel ohne interne Pull-ups: Pin16=%s  Pin17=%s  %s\n",
                l16 ? "HIGH" : "LOW", l17 ? "HIGH" : "LOW",
                (l16 && l17) ? "(externe Pull-ups da)" : "(KEINE externen Pull-ups oder Leitung auf GND)");
  softScan(17, 16);     // richtig herum
  softScan(16, 17);     // vertauscht
  // Takt-Test: je 2000 Winkel-Lesungen, Fehler zählen
  for (uint32_t clk : {100000u, 400000u, 1000000u}) {
    Wire1.begin();
    Wire1.setClock(clk);
    uint32_t err = 0, t0 = micros();
    for (int i = 0; i < 2000; i++) {
      Wire1.beginTransmission(0x36); Wire1.write(0x0C);
      if (Wire1.endTransmission(false) != 0 || Wire1.requestFrom(0x36, 2) != 2) { err++; continue; }
      Wire1.read(); Wire1.read();
    }
    uint32_t us = (micros() - t0) / 2000;
    Serial.printf("  Hardware-Wire1 %4lu kHz: %4lu Fehler von 2000, %lu us pro Lesung\n",
                  (unsigned long)(clk / 1000), (unsigned long)err, (unsigned long)us);
    Wire1.end();
  }
  Wire1.begin();
  Wire1.setClock(100000);
  Wire1.beginTransmission(0x36);
  uint8_t e = Wire1.endTransmission();
  Serial.printf("  Hardware-Wire1 100 kHz, AS5600 0x36: %s (Code %u)\n", e == 0 ? "ANTWORTET" : "keine Antwort", e);
  Wire1.end();
  delay(2000);
}
