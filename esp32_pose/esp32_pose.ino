/*
 * esp32_pose — zyklische Positionsabfrage vom Slamtec-Roboter
 *
 * Protokoll: JSON-RPC über TCP, Port 1445
 * Delimiter: \n\r\n\r\n  (0x0A 0x0D 0x0A 0x0D 0x0A)
 *
 * Abhängigkeiten (Library Manager):
 *   ArduinoJson  >= 6.x  (Benoit Blanchon)
 */

#include <WiFi.h>
#include <ArduinoJson.h>

// ── Konfiguration ────────────────────────────────────────────────────────────

const char* WIFI_SSID  = "Matrix";
const char* WIFI_PASS  = "496C4747346576657271717171";

const char* ROBOT_HOST = "192.168.178.105";
const int   ROBOT_PORT = 1445;
const int   POLL_MS    = 10;   // Abfrageintervall in ms

// ── Interna ──────────────────────────────────────────────────────────────────

static const char DELIM[]   = "\n\r\n\r\n";
static const int  DELIM_LEN = 5;

WiFiClient robot;
String     rxBuf;
uint32_t   reqId  = 1;
uint32_t   lastTx = 0;

// ── Hilfsfunktionen ──────────────────────────────────────────────────────────

void sendGetPose() {
  char msg[96];
  snprintf(msg, sizeof(msg),
    "{\"args\":null,\"command\":\"getpose\",\"request_id\":%u}", reqId++);
  robot.print(msg);
  robot.write((const uint8_t*)DELIM, DELIM_LEN);
}

void handleResponse(const String& json) {
  StaticJsonDocument<512> doc;
  DeserializationError err = deserializeJson(doc, json);
  if (err) {
    Serial.printf("[JSON] %s\n", err.c_str());
    return;
  }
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

// ── Setup ────────────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  delay(400);

  Serial.printf("\nSlamware Pose Monitor\n");
  Serial.printf("WiFi: %s  ", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\nIP: %s\n\n", WiFi.localIP().toString().c_str());
}

// ── Loop ─────────────────────────────────────────────────────────────────────

void loop() {
  // ── WiFi-Reconnect ───────────────────────────────────────────────────────
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Verbindung verloren, reconnecting ...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    delay(5000);
    return;
  }

  // ── TCP-Reconnect ────────────────────────────────────────────────────────
  if (!robot.connected()) {
    rxBuf = "";
    Serial.printf("[TCP] Verbinde %s:%d ...\n", ROBOT_HOST, ROBOT_PORT);
    if (!robot.connect(ROBOT_HOST, ROBOT_PORT)) {
      Serial.println("[TCP] Fehlgeschlagen, retry in 3s");
      delay(3000);
      return;
    }
    Serial.println("[TCP] Verbunden.");
    lastTx = millis() - POLL_MS;   // sofort erste Abfrage senden
  }

  // ── Empfangen ────────────────────────────────────────────────────────────
  while (robot.available()) {
    rxBuf += (char)robot.read();
    int idx = rxBuf.indexOf(DELIM);
    if (idx >= 0) {
      handleResponse(rxBuf.substring(0, idx));
      rxBuf = rxBuf.substring(idx + DELIM_LEN);
    }
  }

  // ── Senden (zyklisch) ────────────────────────────────────────────────────
  if ((uint32_t)(millis() - lastTx) >= (uint32_t)POLL_MS) {
    lastTx = millis();
    sendGetPose();
  }
}
