/*
 * motor_test — Inbetriebnahme Antrieb (Teensy 4.1)
 *
 *   MCP4728 (DAC, Wire)    Kanal A = Geschwindigkeit links, Kanal B = rechts
 *   Richtungs-Pins          DIR_L_PIN / DIR_R_PIN (digital)
 *   Stopp-Pins              STOP_L_PIN / STOP_R_PIN (digital, aktiv wenn Motor stehen soll)
 *   AS5600 links  (Wire1)  SCL1 = Pin 16, SDA1 = Pin 17
 *   AS5600 rechts (Wire2)  SCL2 = Pin 24, SDA2 = Pin 25
 *   (beide AS5600 haben fest die Adresse 0x36 → je ein eigener Bus)
 *
 * Abhängigkeiten: Teensyduino, Adafruit MCP4728
 *
 * Bedienung über Serial (115200, Zeilenende = Newline):
 *   l <pct>   linker Motor, -100..100 (% von MAX_PCT)
 *   r <pct>   rechter Motor
 *   b <pct>   beide Motoren
 *   s         sofortiger Stopp ohne Rampe: DAC 0 + Stopp-Pins aktiv (auch: leere Zeile)
 *   z         Encoder-Zähler nullen
 *   p         Ausgabe an/aus
 *   E         aktuellen DAC-Zustand (muss Stopp sein!) als Einschaltwert ins EEPROM
 *
 * Sicherheit: Ohne neues Kommando stoppen die Motoren nach CMD_TIMEOUT_MS (sofort, wie 's').
 * Stopp-Pins sind ab dem Start aktiv und werden erst bei einem Fahrkommando gelöst.
 * Roboter für die ersten Tests aufbocken!
 */

#include <Wire.h>
#include <Adafruit_MCP4728.h>

// ── Konfiguration (an Hardware anpassen) ─────────────────────────────────────

const int  DIR_L_PIN      = 2;
const int  DIR_R_PIN      = 3;
const int  STOP_L_PIN     = 4;
const int  STOP_R_PIN     = 5;
const bool STOP_ACTIVE    = HIGH;   // Pegel, bei dem der Treiber stoppt — beim Test prüfen
const float GEAR_RATIO    = 1.0f;   // Encoder-Umdrehungen pro Radumdrehung (1.0 = Encoder auf Abtriebswelle)
const bool DIR_L_FWD      = HIGH;   // Pegel für "vorwärts" — beim Test prüfen
const bool DIR_R_FWD      = LOW;    // rechter Motor meist spiegelverkehrt montiert
const bool ENC_L_INVERT   = false;  // so setzen, dass vorwärts = positive Zählrichtung
const bool ENC_R_INVERT   = true;

// DAC: 12 Bit, Referenz VDD → 0..VDD. Mit interner Referenz (2,048 V, Gain 2 = 4,096 V)
// MCP4728_VREF_INTERNAL / MCP4728_GAIN_2X wählen, falls der Treiber das braucht.
const MCP4728_vref_t DAC_VREF = MCP4728_VREF_VDD;
const MCP4728_gain_t DAC_GAIN = MCP4728_GAIN_1X;
const uint16_t DAC_MAX        = 4095;
const float    MAX_PCT        = 30.0f;  // Obergrenze für Tests, später anheben

const float    RAMP_PCT_PER_S = 50.0f;  // max. Änderung der Stellgröße
const uint32_t CMD_TIMEOUT_MS = 3000;
const uint32_t ENC_PERIOD_US  = 1000;   // 1 kHz Encoder-Abtastung
const uint32_t PRINT_MS       = 100;

// ── Motor-Zustand ────────────────────────────────────────────────────────────
// Steht vor allen Funktionen: die Arduino-IDE fügt automatisch erzeugte
// Prototypen vor der ersten Funktion ein, dort muss Motor schon bekannt sein.

Adafruit_MCP4728 dac;
bool  dacOk = false;

struct Motor {
  MCP4728_channel_t ch;
  int  dirPin;
  bool fwdLevel;
  int  stopPin;
  float target = 0.0f;   // % (-100..100)
  float actual = 0.0f;   // nach Rampe
};

Motor motL{MCP4728_CHANNEL_A, DIR_L_PIN, DIR_L_FWD, STOP_L_PIN};
Motor motR{MCP4728_CHANNEL_B, DIR_R_PIN, DIR_R_FWD, STOP_R_PIN};

// ── AS5600 ───────────────────────────────────────────────────────────────────

const uint8_t AS5600_ADDR     = 0x36;
const uint8_t AS5600_STATUS   = 0x0B;  // Bit5 MD (Magnet erkannt), Bit4 ML (zu schwach), Bit3 MH (zu stark)
const uint8_t AS5600_RAWANGLE = 0x0C;

struct Encoder {
  TwoWire* bus;
  bool     invert;
  bool     ok        = false;
  int16_t  lastRaw   = 0;
  int32_t  count     = 0;      // aufsummiert, 4096 pro Umdrehung
  int32_t  countPrev = 0;
  float    cps       = 0.0f;   // counts/s, gefiltert
  uint32_t errors    = 0;
};

Encoder encL{&Wire1, ENC_L_INVERT};
Encoder encR{&Wire2, ENC_R_INVERT};

bool as5600Read(TwoWire* bus, uint8_t reg, uint8_t* buf, uint8_t n) {
  bus->beginTransmission(AS5600_ADDR);
  bus->write(reg);
  if (bus->endTransmission(false) != 0) return false;
  if (bus->requestFrom(AS5600_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = bus->read();
  return true;
}

int16_t as5600Raw(Encoder& e) {
  uint8_t b[2];
  if (!as5600Read(e.bus, AS5600_RAWANGLE, b, 2)) return -1;
  return ((b[0] & 0x0F) << 8) | b[1];
}

void encoderInit(Encoder& e, const char* name) {
  e.bus->begin();
  e.bus->setClock(400000);
  uint8_t st = 0;
  if (!as5600Read(e.bus, AS5600_STATUS, &st, 1)) {
    Serial.printf("[%s] AS5600 antwortet nicht\n", name);
    return;
  }
  Serial.printf("[%s] AS5600 Status 0x%02X  Magnet:%s%s%s\n", name, st,
                (st & 0x20) ? "ja" : "NEIN",
                (st & 0x10) ? " ZU SCHWACH" : "",
                (st & 0x08) ? " ZU STARK" : "");
  int16_t raw = as5600Raw(e);
  e.ok      = raw >= 0;
  e.lastRaw = raw;
}

void encoderUpdate(Encoder& e) {
  int16_t raw = as5600Raw(e);
  if (raw < 0) { e.errors++; return; }
  int16_t d = raw - e.lastRaw;           // Überlauf 4095↔0 auflösen
  if (d >  2048) d -= 4096;
  if (d < -2048) d += 4096;
  e.lastRaw = raw;
  e.count  += e.invert ? -d : d;
}

void encoderVelocity(Encoder& e, float dt) {
  float v = (e.count - e.countPrev) / dt;
  e.countPrev = e.count;
  e.cps += 0.3f * (v - e.cps);           // leichter Tiefpass
}

// ── Motoren ──────────────────────────────────────────────────────────────────

void motorWrite(Motor& m) {
  float pct = constrain(m.actual, -100.0f, 100.0f);
  uint16_t val = (uint16_t)(fabsf(pct) / 100.0f * MAX_PCT / 100.0f * DAC_MAX + 0.5f);
  // Stopp-Pin nur aktiv, wenn der Motor stehen soll — nicht beim Nulldurchgang
  // eines Richtungswechsels (dann ist target != 0)
  bool halt = (m.actual == 0.0f && m.target == 0.0f);
  if (halt) digitalWrite(m.stopPin, STOP_ACTIVE);
  // Richtungs-Pin nur umschalten, wenn die Rampe durch 0 gelaufen ist (val == 0 dort)
  digitalWrite(m.dirPin, pct >= 0 ? m.fwdLevel : !m.fwdLevel);
  if (dacOk) dac.setChannelValue(m.ch, val, DAC_VREF, DAC_GAIN);
  if (!halt) digitalWrite(m.stopPin, !STOP_ACTIVE);
}

void motorRamp(Motor& m, float dt) {
  float step = RAMP_PCT_PER_S * dt;
  float diff = m.target - m.actual;
  // beim Richtungswechsel erst auf 0 rampen
  if (m.actual != 0.0f && (m.target > 0) != (m.actual > 0)) diff = -m.actual;
  m.actual += constrain(diff, -step, step);
  if (fabsf(m.actual) < 1e-3f) m.actual = 0.0f;
  motorWrite(m);
}

// Sofortiger Stopp ohne Rampe
void stopAll() {
  motL.target = motR.target = 0.0f;
  motL.actual = motR.actual = 0.0f;
  motorWrite(motL);
  motorWrite(motR);
}

// ── Kommandos ────────────────────────────────────────────────────────────────

uint32_t lastCmd  = 0;
bool     printing = true;
char     line[48];
size_t   lineLen  = 0;

void handleLine(char* s) {
  while (*s == ' ') s++;
  char c = *s;
  float v = (c != '\0') ? atof(s + 1) : 0.0f;
  v = constrain(v, -100.0f, 100.0f);
  lastCmd = millis();
  switch (c) {
    case 'l': motL.target = v; break;
    case 'r': motR.target = v; break;
    case 'b': motL.target = motR.target = v; break;
    case 'z': encL.count = encL.countPrev = encR.count = encR.countPrev = 0; break;
    case 'p': printing = !printing; break;
    case 'E':
      if (motL.actual != 0.0f || motR.actual != 0.0f) {
        Serial.println("[E] Abgelehnt: Motoren müssen stehen");
      } else if (dacOk && dac.saveToEEPROM()) {
        Serial.println("[E] Stopp-Werte als Einschaltwerte gespeichert");
      } else {
        Serial.println("[E] EEPROM-Schreiben fehlgeschlagen");
      }
      break;
    default: stopAll(); break;   // 's', leere Zeile, Unbekanntes → Stopp
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n' || lineLen >= sizeof(line) - 1) {
      line[lineLen] = '\0';
      handleLine(line);
      lineLen = 0;
    } else {
      line[lineLen++] = c;
    }
  }
}

// ── Setup / Loop ─────────────────────────────────────────────────────────────

void setup() {
  // Stopp-Pins zuerst aktiv setzen, bevor irgendetwas anderes passiert
  digitalWrite(STOP_L_PIN, STOP_ACTIVE);
  digitalWrite(STOP_R_PIN, STOP_ACTIVE);
  pinMode(STOP_L_PIN, OUTPUT);
  pinMode(STOP_R_PIN, OUTPUT);
  pinMode(DIR_L_PIN, OUTPUT);
  pinMode(DIR_R_PIN, OUTPUT);

  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  Serial.println("\nmotor_test — Teensy 4.1");

  Wire.begin();
  Wire.setClock(400000);
  dacOk = dac.begin(MCP4728_I2CADDR_DEFAULT, &Wire);
  Serial.printf("[DAC] MCP4728 %s\n", dacOk ? "gefunden" : "NICHT gefunden");
  motorWrite(motL);
  motorWrite(motR);

  encoderInit(encL, "L");
  encoderInit(encR, "R");

  lastCmd = millis();
  Serial.println("Kommandos: l/r/b <pct>, s, z, p, E\n");
}

void loop() {
  static elapsedMicros encTimer;
  static elapsedMillis ctlTimer, printTimer;

  readSerial();

  if (encTimer >= ENC_PERIOD_US) {
    encTimer -= ENC_PERIOD_US;
    encoderUpdate(encL);
    encoderUpdate(encR);
  }

  if (ctlTimer >= 10) {                        // 100 Hz Rampe + Geschwindigkeit
    float dt = ctlTimer / 1000.0f;
    ctlTimer = 0;
    if (millis() - lastCmd > CMD_TIMEOUT_MS) stopAll();
    motorRamp(motL, dt);
    motorRamp(motR, dt);
    encoderVelocity(encL, dt);
    encoderVelocity(encR, dt);
  }

  if (printing && printTimer >= PRINT_MS) {
    printTimer = 0;
    Serial.printf("L: %+6.1f%%  cnt=%8ld  %+8.2f U/s  err=%lu   |   "
                  "R: %+6.1f%%  cnt=%8ld  %+8.2f U/s  err=%lu\n",
                  motL.actual, (long)encL.count, encL.cps / 4096.0f / GEAR_RATIO, (unsigned long)encL.errors,
                  motR.actual, (long)encR.count, encR.cps / 4096.0f / GEAR_RATIO, (unsigned long)encR.errors);
  }
}
