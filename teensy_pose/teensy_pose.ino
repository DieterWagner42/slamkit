/*
 * teensy_pose — zyklische Positionsabfrage vom Slamtec-Roboter (Teensy 4.1, Ethernet)
 *
 * Protokoll: JSON-RPC über TCP, Port 1445
 * Delimiter: \n\r\n\r\n  (0x0A 0x0D 0x0A 0x0D 0x0A)
 *
 * Hardware: Teensy 4.1 + PJRC Ethernet Kit (RJ45-MagJack), Kabel ins LAN des Roboters
 *
 * Abhängigkeiten:
 *   Teensyduino (Board-Paket "Teensy" von PJRC)
 *   QNEthernet   (Shawn Silverman)
 *   ArduinoJson  >= 7.x  (Benoit Blanchon)
 *
 * Anders als esp32_pose wird erst nach Eingang der Antwort (oder nach
 * RESP_TIMEOUT_MS) die nächste Anfrage gesendet — kein Rückstau beim Roboter.
 */

#include <QNEthernet.h>
#include <ArduinoJson.h>

using namespace qindesign::network;

// ── Konfiguration ────────────────────────────────────────────────────────────

const IPAddress ROBOT_IP(192, 168, 178, 182);   // Orange Pi (Slamkit); über Patchkabel: 10.42.0.1
const uint16_t  ROBOT_PORT      = 1445;
const uint32_t  POLL_MS         = 10;     // min. Abstand zwischen zwei Anfragen
const uint32_t  RESP_TIMEOUT_MS = 1000;   // Antwort verloren → nächste Anfrage
const uint32_t  DHCP_TIMEOUT_MS = 15000;

// ── Interna ──────────────────────────────────────────────────────────────────

static const char DELIM[]   = "\n\r\n\r\n";
static const int  DELIM_LEN = 5;

EthernetClient robot;
char     rxBuf[2048];
size_t   rxLen    = 0;
uint32_t reqId    = 1;
uint32_t pendingId = 0;      // 0 = keine Anfrage offen
uint32_t lastTx   = 0;

// ── Hilfsfunktionen ──────────────────────────────────────────────────────────

void sendGetPose() {
  char msg[128];
  int n = snprintf(msg, sizeof(msg) - DELIM_LEN,
    "{\"args\":null,\"command\":\"getpose\",\"request_id\":%lu}",
    (unsigned long)reqId);
  memcpy(msg + n, DELIM, DELIM_LEN);
  robot.writeFully((const uint8_t*)msg, n + DELIM_LEN);
  robot.flush();             // QNEthernet puffert sonst bis zum nächsten Segment
  pendingId = reqId++;
  lastTx    = millis();
}

void handleResponse(const char* json, size_t len) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, json, len);
  if (err) {
    Serial.printf("[JSON] %s\n", err.c_str());
    return;
  }
  uint32_t id = doc["request_id"] | 0u;
  if (id != pendingId) return;   // verspätete Antwort auf eine abgelaufene Anfrage
  pendingId = 0;

  JsonObject r = doc["result"];
  if (!r) return;
  int code = r["code"] | 0;
  if (code != 1) {
    Serial.printf("[pose] code=%d\n", code);
    return;
  }
  float x   = r["x"]   | 0.0f;
  float y   = r["y"]   | 0.0f;
  float yaw = r["yaw"] | 0.0f;
  Serial.printf("x=%8.4f  y=%8.4f  yaw=%+7.2f deg\n",
                x, y, yaw * 180.0f / (float)M_PI);
}

// Sucht DELIM im Puffer; liefert Index oder -1
int findDelim() {
  for (size_t i = 0; i + DELIM_LEN <= rxLen; i++) {
    if (memcmp(rxBuf + i, DELIM, DELIM_LEN) == 0) return (int)i;
  }
  return -1;
}

// ── Setup ────────────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  Serial.printf("\nSlamware Pose Monitor (Teensy 4.1)\n");
  Serial.print("Ethernet (DHCP) ");
  if (!Ethernet.begin()) {
    Serial.println("\n[ETH] Start fehlgeschlagen");
    while (true) delay(1000);
  }
  while (!Ethernet.waitForLocalIP(DHCP_TIMEOUT_MS)) {
    Serial.print(Ethernet.linkState() ? "." : "(kein Link) ");
  }
  IPAddress ip = Ethernet.localIP();
  Serial.printf("\nIP: %u.%u.%u.%u\n\n", ip[0], ip[1], ip[2], ip[3]);
}

// ── Loop ─────────────────────────────────────────────────────────────────────

void loop() {
  // ── Link-Check ───────────────────────────────────────────────────────────
  if (!Ethernet.linkState()) {
    if (robot.connected()) robot.stop();
    Serial.println("[ETH] Kein Link (Kabel?), warte ...");
    delay(1000);
    return;
  }

  // ── TCP-Reconnect ────────────────────────────────────────────────────────
  if (!robot.connected()) {
    rxLen     = 0;
    pendingId = 0;
    Serial.printf("[TCP] Verbinde %u.%u.%u.%u:%u ...\n",
                  ROBOT_IP[0], ROBOT_IP[1], ROBOT_IP[2], ROBOT_IP[3], ROBOT_PORT);
    if (!robot.connect(ROBOT_IP, ROBOT_PORT)) {
      Serial.println("[TCP] Fehlgeschlagen, retry in 3s");
      delay(3000);
      return;
    }
    robot.setNoDelay(true);
    Serial.println("[TCP] Verbunden.");
  }

  // ── Empfangen ────────────────────────────────────────────────────────────
  int avail;
  while ((avail = robot.available()) > 0) {
    size_t room = sizeof(rxBuf) - rxLen;
    if (room == 0) {
      Serial.println("[RX] Pufferüberlauf, verwerfe");
      rxLen = 0;
      room  = sizeof(rxBuf);
    }
    rxLen += robot.read((uint8_t*)rxBuf + rxLen, min((size_t)avail, room));

    int idx;
    while ((idx = findDelim()) >= 0) {
      handleResponse(rxBuf, idx);
      size_t rest = rxLen - (idx + DELIM_LEN);
      memmove(rxBuf, rxBuf + idx + DELIM_LEN, rest);
      rxLen = rest;
    }
  }

  // ── Senden (eine Anfrage zur Zeit) ───────────────────────────────────────
  uint32_t now = millis();
  if (pendingId != 0) {
    if (now - lastTx < RESP_TIMEOUT_MS) return;
    Serial.printf("[pose] Timeout (id=%lu)\n", (unsigned long)pendingId);
    pendingId = 0;
  }
  if (now - lastTx >= POLL_MS) sendGetPose();
}
