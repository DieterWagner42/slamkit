/*
 * mower_base — Fahrwerk des Mähroboters auf dem Teensy 4.1
 *
 * Aufgaben (harte Echtzeit, alles andere macht der Raspberry Pi):
 *   - AS5600-Radencoder mit 1 kHz lesen (I2C 400 kHz; Übersetzung ≈ 73 → Encoder dreht schnell,
 *     bei 0,5 m/s 63 U/s → 16 Messungen pro Encoder-Umdrehung)
 *   - Radgeschwindigkeit regeln: Spannungs-Kennlinie (calcADC aus SlamkitMower) als
 *     Vorsteuerung + PI auf die gemessene Radgeschwindigkeit, Beschleunigung begrenzt
 *   - Odometrie (Differentialantrieb) integrieren
 *   - Akkuspannung/-strom über INA3221, Warnstufen "schwach" (→ zur Station) und "kritisch"
 *   - Lichtschranke zählen (Geschwindigkeits-Kalibrierung)
 *   - UDP mit dem Pi: STAT (100 Hz) senden, CMD empfangen
 *   - Watchdog: 250 ms kein gültiges CMD → bremsen
 *
 * Protokoll: pi/mower_proto.py (beide Seiten müssen übereinstimmen!)
 * Netz: Patchkabel Pi ↔ Teensy, Pi 10.42.0.1, Teensy 10.42.0.2
 *
 * Abhängigkeiten: Teensyduino, QNEthernet, Adafruit MCP4728, Adafruit INA3221
 */

#include <Wire.h>
#include <QNEthernet.h>
#include <Adafruit_MCP4728.h>
#include <Adafruit_INA3221.h>

namespace qn = qindesign::network;

// ── Netzwerk ───────────────────────────────────────────────────────────────────

const IPAddress TEENSY_IP(10, 42, 0, 2);
const IPAddress NETMASK(255, 255, 255, 0);
const IPAddress PI_IP(10, 42, 0, 1);
const uint16_t  STAT_PORT = 5600;          // auf dem Pi
const uint16_t  CMD_PORT  = 5601;          // hier

// ── Fahrwerk (aus SlamkitMower/Motors.h, Motors.cpp) ───────────────────────────

const float WHEEL_CIRC     = 0.583f;       // m (Radradius 0,0927 m)
const float TRACK_WIDTH    = 0.30f;        // m
const float COUNTS_PER_REV = 300000.0f;    // AS5600-Zählschritte pro Radumdrehung (≈ 73,2 × 4096)
const bool  ENC_L_INVERT   = true;         // wie SlamkitMower: links / -300000
const bool  ENC_R_INVERT   = false;
const float V_MAX          = 0.5f;         // m/s
const float ACCEL          = 0.8f;         // m/s² Rampe je Rad
const float M_PER_COUNT    = WHEEL_CIRC / COUNTS_PER_REV;

// ── Pins (an Verdrahtung anpassen) ─────────────────────────────────────────────

const int  DIR_L_PIN   = 2;
const int  DIR_R_PIN   = 3;
const int  BRAKE_PIN   = 4;
const int  LSR_PIN     = 5;                // Lichtschranke
const int  ESTOP_PIN   = -1;               // Not-Aus-Eingang (LOW = Not-Aus), -1 = keiner
const bool DIR_L_FWD   = LOW;              // wie SlamkitMower
const bool DIR_R_FWD   = HIGH;
const bool BRAKE_ON    = LOW;              // SlamkitMower: HIGH = fahren, LOW = bremsen

// DAC MCP4728 an Wire (Pin 18/19): A = links, C = rechts. INA3221 ebenfalls an Wire.
const MCP4728_channel_t DAC_L = MCP4728_CHANNEL_A;
const MCP4728_channel_t DAC_R = MCP4728_CHANNEL_C;
const uint8_t INA_ADDR   = 0x40;
const uint8_t INA_CHARGE = 0;              // INA3221 Kanal 1 (Bibliothek zählt ab 0): Ladespannung/-strom
const uint8_t INA_BATT   = 2;              // INA3221 Kanal 3: Akkuspannung/-strom
const float   INA_SHUNT  = 0.1f;           // Ohm (übliche INA3221-Platinen) – an Platine anpassen
const float   CHARGE_MIN_A = 0.10f;        // ab diesem Ladestrom gilt "lädt"
const float   BATT_NOMINAL = 18.0f;        // V, falls INA3221 fehlt
// Akku-Warnung (5S LiPo/Li-Ion, 18,5 V nominal, 37 Wh): "schwach" → Pi bricht ab und fährt zur
// Station; "kritisch" → sofort anhalten lassen. Zeitfilter gegen kurze Einbrüche unter Last,
// Rücknahme erst bei deutlich höherer Spannung (Laden).
const float    BATT_LOW_V   = 17.0f;       // 3,4 V/Zelle
const float    BATT_CRIT_V  = 16.0f;       // 3,2 V/Zelle
const float    BATT_HYST_V  = 0.8f;
const uint32_t BATT_LOW_MS  = 10000;
const uint32_t BATT_CRIT_MS = 5000;

// ── Regelung ───────────────────────────────────────────────────────────────────

const float KP = 2000.0f;                  // DAC-Schritte pro (m/s) Abweichung
const float KI = 4000.0f;                  // DAC-Schritte pro (m/s · s)
const float I_LIMIT = 800.0f;

const uint32_t ENC_PERIOD_US  = 1000;      // 1 kHz (2 Lesungen à ~135 us bei 400 kHz)
const uint32_t CTRL_PERIOD_US = 5000;      // 200 Hz
const uint32_t STAT_PERIOD_US = 10000;     // 100 Hz
const uint32_t INA_PERIOD_MS  = 100;       // 10 Hz
const uint32_t WATCHDOG_MS    = 250;

// ── Protokoll (identisch zu pi/mower_proto.py) ─────────────────────────────────

struct __attribute__((packed)) StatPacket {
  char     magic[4];                       // "MWST"
  uint8_t  ver, flags;
  uint16_t seq;
  uint32_t t_us;
  float    x, y, th, v, w, vl, vr, batt_v, batt_a, chg_v, chg_a;
  uint16_t cmd_seq, enc_err_l, enc_err_r, lsr_count, lsr_period_ms;
  uint16_t crc;
};
struct __attribute__((packed)) CmdPacket {
  char     magic[4];                       // "MWCM"
  uint8_t  ver, mode;
  uint16_t seq;
  float    a, b;
  uint16_t crc;
};
static_assert(sizeof(StatPacket) == 68, "STAT muss 68 Byte haben (mower_proto.py)");
static_assert(sizeof(CmdPacket) == 18, "CMD muss 18 Byte haben (mower_proto.py)");

enum : uint8_t { MODE_STOP = 0, MODE_DRIVE = 1, MODE_WHEELS = 2, MODE_RESET_ODOM = 3, MODE_COAST = 4 };
enum : uint8_t { F_BRAKE = 0x01, F_WATCHDOG = 0x02, F_ENC_ERROR = 0x04, F_INA_OK = 0x08, F_ESTOP = 0x10,
                 F_BATT_LOW = 0x20, F_BATT_CRIT = 0x40, F_CHARGING = 0x80 };


// ── Datentypen (vor allen Funktionen: die Arduino-IDE setzt automatisch erzeugte
//    Prototypen vor die erste Funktion, dort müssen die Typen schon bekannt sein) ──

const int VEL_WINDOW = 10;                 // Proben (= 10 ms bei 1 kHz) für die Geschwindigkeit

struct Encoder {
  TwoWire* bus;
  bool     invert;
  int16_t  lastRaw = -1;
  int32_t  count = 0;
  uint16_t errors = 0;
  int32_t  ring[VEL_WINDOW] = {0};
  uint8_t  ringPos = 0;
};
Encoder encL{&Wire1, ENC_L_INVERT};
Encoder encR{&Wire2, ENC_R_INVERT};

struct Wheel {
  int dirPin; bool fwdLevel; MCP4728_channel_t ch;
  float target = 0;        // m/s nach Rampe
  float meas = 0;          // m/s gemessen
  float integ = 0;
  uint16_t out = 0;
};
Wheel whL{DIR_L_PIN, DIR_L_FWD, DAC_L};
Wheel whR{DIR_R_PIN, DIR_R_FWD, DAC_R};

uint16_t crc16(const uint8_t* d, size_t n) {          // CRC-16/CCITT-FALSE
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

// ── AS5600 ─────────────────────────────────────────────────────────────────────

const uint8_t AS5600_ADDR = 0x36;



void as5600Init(TwoWire* bus) {
  bus->begin();
  // 400 kHz: mit den Pull-ups im Roboter gemessen 0 Fehler; 1 MHz scheitert (Pull-ups zu schwach,
  // mit 2,2 kOhm nach 3,3 V wäre 1 MHz möglich)
  bus->setClock(400000);
  // CONF (0x07/0x08): Slow-Filter 2x (SF=11), sonst Standard → wenig Verzögerung bei hoher Drehzahl.
  // Nur flüchtig (kein BURN).
  bus->beginTransmission(AS5600_ADDR);
  bus->write(0x07); bus->write(0x03); bus->write(0x00);
  bus->endTransmission();
}

int16_t as5600Raw(TwoWire* bus) {
  bus->beginTransmission(AS5600_ADDR);
  bus->write(0x0C);                        // RAW ANGLE
  if (bus->endTransmission(false) != 0) return -1;
  if (bus->requestFrom(AS5600_ADDR, (uint8_t)2) != 2) return -1;
  uint8_t hi = bus->read(), lo = bus->read();
  return ((hi & 0x0F) << 8) | lo;
}

void encoderSample(Encoder& e) {
  int16_t raw = as5600Raw(e.bus);
  if (raw < 0) { e.errors++; return; }
  if (e.lastRaw >= 0) {
    int16_t d = raw - e.lastRaw;           // Überlauf 4095↔0 (setzt < 2048 Schritte je Probe voraus)
    if (d >  2048) d -= 4096;
    if (d < -2048) d += 4096;
    e.count += e.invert ? -d : d;
  }
  e.lastRaw = raw;
  e.ring[e.ringPos] = e.count;
  e.ringPos = (e.ringPos + 1) % VEL_WINDOW;
}

float encoderVelocity(const Encoder& e) {  // m/s über das letzte Fenster
  int32_t oldest = e.ring[e.ringPos];      // ältester Eintrag
  return (e.count - oldest) * M_PER_COUNT / (VEL_WINDOW * ENC_PERIOD_US * 1e-6f);
}

// ── Motoren ────────────────────────────────────────────────────────────────────

Adafruit_MCP4728 dac;
Adafruit_INA3221 ina;
bool dacOk = false, inaOk = false;
float battV = BATT_NOMINAL, battA = 0, chgV = 0, chgA = 0;
bool  charging = false;
bool  battLow = false, battCrit = false;

void batteryCheck() {                      // alle INA_PERIOD_MS
  static uint32_t lowSince = 0, critSince = 0;
  uint32_t now = millis();
  if (battV < BATT_LOW_V)  { if (!lowSince) lowSince = now; } else lowSince = 0;
  if (battV < BATT_CRIT_V) { if (!critSince) critSince = now; } else critSince = 0;
  if (lowSince && now - lowSince >= BATT_LOW_MS) battLow = true;
  if (critSince && now - critSince >= BATT_CRIT_MS) battCrit = true;
  if (battV > BATT_LOW_V + BATT_HYST_V) battLow = false;
  if (battV > BATT_CRIT_V + BATT_HYST_V) battCrit = false;
}

// Kennlinie Geschwindigkeit → DAC-Wert, abhängig von der Akkuspannung (SlamkitMower calcADC)
float calcADC(float vel, float V) {
  float off   = 500.0f - (V - 17.0f) * 20.0f;
  float scale = 100.0f * V * V - 3900.0f * V + 37600.0f;
  float adc   = off + (vel - 0.04226169f) * (7070.45413f + scale);
  if (vel > 0.0f && adc < 450.0f) adc = 450.0f;
  return adc;
}



void wheelControl(Wheel& w, float setpoint, float dt) {
  w.target += constrain(setpoint - w.target, -ACCEL * dt, ACCEL * dt);   // Rampe (läuft durch 0)
  if (fabsf(w.target) < 0.005f) {
    w.target = 0; w.integ = 0; w.out = 0;
  } else {
    float sgn = w.target > 0 ? 1.0f : -1.0f;
    float err = fabsf(w.target) - sgn * w.meas;                          // in Fahrtrichtung
    w.integ = constrain(w.integ + KI * err * dt, -I_LIMIT, I_LIMIT);
    float u = calcADC(fabsf(w.target), battV) + KP * err + w.integ;
    w.out = (uint16_t)constrain(u, 0.0f, 4095.0f);
    digitalWrite(w.dirPin, w.target > 0 ? w.fwdLevel : !w.fwdLevel);
  }
  if (dacOk) dac.setChannelValue(w.ch, w.out);
}

// ── Zustand ────────────────────────────────────────────────────────────────────

qn::EthernetUDP udp;
IPAddress piAddr = PI_IP;
uint8_t  mode = MODE_STOP;
float    cmdA = 0, cmdB = 0;
uint16_t cmdSeq = 0, statSeq = 0;
uint32_t lastCmdMs = 0;
bool     watchdog = true;

double   odomX = 0, odomY = 0, odomTh = 0;
int32_t  prevL = 0, prevR = 0;
float    baseV = 0, baseW = 0;

volatile uint16_t lsrCount = 0;
volatile uint32_t lsrLastMs = 0, lsrPeriodMs = 0;
void lsrIsr() {
  uint32_t now = millis();
  lsrPeriodMs = now - lsrLastMs;
  lsrLastMs = now;
  lsrCount++;
}

void receiveCommands() {
  int n;
  while ((n = udp.parsePacket()) > 0) {
    CmdPacket p;
    if (n != (int)sizeof(p)) { udp.read((uint8_t*)&p, 0); continue; }
    udp.read((uint8_t*)&p, sizeof(p));
    if (memcmp(p.magic, "MWCM", 4) != 0 || crc16((uint8_t*)&p, sizeof(p) - 2) != p.crc) continue;
    piAddr = udp.remoteIP();               // Antworten an den Absender
    cmdSeq = p.seq; lastCmdMs = millis();
    if (p.mode == MODE_RESET_ODOM) {
      odomX = odomY = odomTh = 0;
      mode = MODE_STOP;
    } else {
      mode = p.mode; cmdA = p.a; cmdB = p.b;
    }
  }
}

void control(float dt) {
  // Odometrie
  int32_t cl = encL.count, cr = encR.count;
  float dL = (cl - prevL) * M_PER_COUNT, dR = (cr - prevR) * M_PER_COUNT;
  prevL = cl; prevR = cr;
  float ds = 0.5f * (dL + dR), dth = (dR - dL) / TRACK_WIDTH;
  double mid = odomTh + 0.5 * dth;
  odomX += ds * cos(mid);
  odomY += ds * sin(mid);
  odomTh = atan2(sin(odomTh + dth), cos(odomTh + dth));

  whL.meas = encoderVelocity(encL);
  whR.meas = encoderVelocity(encR);
  baseV = 0.5f * (whL.meas + whR.meas);
  baseW = (whR.meas - whL.meas) / TRACK_WIDTH;

  // Sollwerte
  watchdog = millis() - lastCmdMs > WATCHDOG_MS;
  bool estop = ESTOP_PIN >= 0 && digitalRead(ESTOP_PIN) == LOW;
  float sl = 0, sr = 0;
  if (!watchdog && !estop) {
    if (mode == MODE_DRIVE) {
      sl = cmdA - cmdB * TRACK_WIDTH / 2;
      sr = cmdA + cmdB * TRACK_WIDTH / 2;
    } else if (mode == MODE_WHEELS) {
      sl = cmdA; sr = cmdB;
    }
    float m = max(fabsf(sl), fabsf(sr));   // Kurvenverhältnis bei Begrenzung erhalten
    if (m > V_MAX) { sl *= V_MAX / m; sr *= V_MAX / m; }
  }
  bool hardStop = watchdog || estop || mode == MODE_STOP;
  if (hardStop) { whL.target = whR.target = 0; }                       // sofort, ohne Rampe
  wheelControl(whL, sl, dt);
  wheelControl(whR, sr, dt);

  bool coast = !hardStop && mode == MODE_COAST;
  bool still = whL.target == 0 && whR.target == 0 && fabsf(whL.meas) < 0.02f && fabsf(whR.meas) < 0.02f;
  digitalWrite(BRAKE_PIN, (hardStop || (still && !coast)) ? BRAKE_ON : !BRAKE_ON);
}

void sendStat() {
  StatPacket s;
  memcpy(s.magic, "MWST", 4);
  s.ver = 2;
  bool estop = ESTOP_PIN >= 0 && digitalRead(ESTOP_PIN) == LOW;
  s.flags = (digitalRead(BRAKE_PIN) == BRAKE_ON ? F_BRAKE : 0) | (watchdog ? F_WATCHDOG : 0) |
            ((encL.errors || encR.errors) ? F_ENC_ERROR : 0) | (inaOk ? F_INA_OK : 0) | (estop ? F_ESTOP : 0) |
            (battLow ? F_BATT_LOW : 0) | (battCrit ? F_BATT_CRIT : 0) | (charging ? F_CHARGING : 0);
  s.seq = statSeq++;
  s.t_us = micros();
  s.x = odomX; s.y = odomY; s.th = odomTh;
  s.v = baseV; s.w = baseW; s.vl = whL.meas; s.vr = whR.meas;
  s.batt_v = battV; s.batt_a = battA; s.chg_v = chgV; s.chg_a = chgA;
  s.cmd_seq = cmdSeq;
  s.enc_err_l = encL.errors; s.enc_err_r = encR.errors;
  noInterrupts(); s.lsr_count = lsrCount; s.lsr_period_ms = min(lsrPeriodMs, 65535u); interrupts();
  s.crc = crc16((uint8_t*)&s, sizeof(s) - 2);
  udp.send(piAddr, STAT_PORT, (uint8_t*)&s, sizeof(s));
}

// ── Setup / Loop ───────────────────────────────────────────────────────────────

void setup() {
  // Sicherer Anfangszustand zuerst: Bremse an, DAC 0
  digitalWrite(BRAKE_PIN, BRAKE_ON);
  pinMode(BRAKE_PIN, OUTPUT);
  pinMode(DIR_L_PIN, OUTPUT);
  pinMode(DIR_R_PIN, OUTPUT);
  if (ESTOP_PIN >= 0) pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(LSR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LSR_PIN), lsrIsr, FALLING);

  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  dacOk = dac.begin(0x60, &Wire);
  if (dacOk) { dac.setChannelValue(DAC_L, 0); dac.setChannelValue(DAC_R, 0); }
  inaOk = ina.begin(INA_ADDR, &Wire);
  if (inaOk) { ina.setShuntResistance(INA_BATT, INA_SHUNT); ina.setShuntResistance(INA_CHARGE, INA_SHUNT); }

  as5600Init(&Wire1);
  as5600Init(&Wire2);
  encoderSample(encL); encoderSample(encR);
  prevL = encL.count; prevR = encR.count;

  qn::Ethernet.begin(TEENSY_IP, NETMASK, PI_IP);
  udp.begin(CMD_PORT);
}

void loop() {
  static elapsedMicros encTimer, ctrlTimer, statTimer;
  static elapsedMillis inaTimer, logTimer;

  if (encTimer >= ENC_PERIOD_US) {
    encTimer -= ENC_PERIOD_US;
    if (encTimer > 4 * ENC_PERIOD_US) encTimer = 0;   // nach langer Blockade nicht nachholen
    encoderSample(encL);
    encoderSample(encR);
  }
  receiveCommands();
  if (ctrlTimer >= CTRL_PERIOD_US) {
    float dt = ctrlTimer * 1e-6f;
    ctrlTimer = 0;
    control(dt);
  }
  if (statTimer >= STAT_PERIOD_US) {
    statTimer -= STAT_PERIOD_US;
    if (statTimer > STAT_PERIOD_US) statTimer = 0;
    sendStat();
  }
  if (inaTimer >= INA_PERIOD_MS) {
    inaTimer = 0;
    if (inaOk) {
      float v = ina.getBusVoltage(INA_BATT);
      if (v > 5.0f && v < 40.0f) battV += 0.2f * (v - battV);      // leicht glätten
      battA = ina.getCurrentAmps(INA_BATT);
      chgV  = ina.getBusVoltage(INA_CHARGE);
      chgA  = ina.getCurrentAmps(INA_CHARGE);
      charging = chgA > CHARGE_MIN_A;
      batteryCheck();
    }
  }
  if (logTimer >= 1000) {
    logTimer = 0;
    Serial.printf("mode=%u %s  v=%.3f w=%.3f  L %.3f/%.3f dac=%u  R %.3f/%.3f dac=%u  bat=%.2fV  "
                  "odom %.3f %.3f %.1f°  encErr %u/%u  dac=%d ina=%d\n",
                  mode, watchdog ? "WATCHDOG" : "", baseV, baseW,
                  whL.target, whL.meas, whL.out, whR.target, whR.meas, whR.out, battV,
                  odomX, odomY, odomTh * 180 / M_PI, encL.errors, encR.errors, dacOk, inaOk);
  }
}
