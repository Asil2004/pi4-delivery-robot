/*
 * esp8266_street_bridge.ino
 * -------------------------
 * UNO+WiFi R3 (ATmega328P + ESP8266 + 4MB Flash + CH340G) — Single-Board Motor Bridge
 * + Built-in Captive Portal Wi-Fi Setup ("StreetRobot-Setup" -> http://192.168.4.1)
 * + EEPROM Persistent Config (zero external libraries!)
 *
 * DIP KALIT SOZLAMALARI (8-position DIP switch on UNO+WiFi R3):
 *   1) ATmega328P (uno_l293d_omni.ino) yuklash ("Arduino Uno"):
 *      DIP 3, 4 = ON    |  qolganlari (1,2,5,6,7,8) = OFF
 *   2) ESP8266 (ushbu fayl) yuklash ("Generic ESP8266 Module", 4MB):
 *      DIP 5, 6, 7 = ON |  qolganlari (1,2,3,4,8) = OFF
 *   3) ISH REJIMI (ESP8266 <-> ATmega328P ichki UART @ 115200):
 *      DIP 1, 2 = ON    |  qolganlari (3,4,5,6,7,8) = OFF
 *
 * WI-FI SOZLASH PORTALI (telefondan, qayta kod yuklamasdan!):
 *   - Wi-Fi saqlanmagan bo'lsa, 15 s da ulana olmasa, ish paytida 30 s uzilib qolsa,
 *     yoki GPIO 4 (AUX1) ni GND ga tekkizib RST bosilsa:
 *     plata ochiq "StreetRobot-Setup" Wi-Fi nuqtasini ochadi!
 *   - Telefondan ulanib http://192.168.4.1 ni oching, 2.4 GHz Wi-Fi ni tanlab
 *     parolini kiriting va "Saqlash va Ulash" ni bosing.
 *
 * MUHIM:
 *   - Serial (UART0) to'g'ridan-to'g'ri ATmega328P ga ulangan!
 *     Shuning uchun Serial ga HECH QACHON debug matni yozmang — faqat Uno buyruqlari!
 *   - ESP8266 faqat 2.4 GHz Wi-Fi ni qo'llab-quvvatlaydi (BLE yo'q).
 *
 * LED_BUILTIN (GPIO 2, active-LOW) indikatorlari:
 *   - 120 ms tez miltillash         : Wi-Fi ulanmoqda
 *   - 2 marta qisqa (double-blink)  : StreetRobot-Setup portali faol (192.168.4.1)
 *   - 700 ms sekin miltillash       : Wi-Fi + Relay ulangan (STOP / kutish)
 *   - Doimiy yonib turish           : Faol harakat (V,...)
 *   - O'chiq                        : Relay xato / watchdog STOP
 *
 * AUX PWM pinlari: GPIO 4, 12, 13, 14 (boot pinlari 0, 2, 15 ga tegilmaydi).
 * Zero external libraries! (Built-in ESP8266 Arduino core)
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WiFiClientSecureBearSSL.h>
#include <ESP8266HTTPClient.h>
#include <ESP8266WebServer.h>
#include <DNSServer.h>
#include <EEPROM.h>

#if __has_include("wifi_secrets.h")
  #include "wifi_secrets.h"
#else
  #include "wifi_secrets.example.h"
#endif

static const uint32_t      UNO_BAUD               = 115200;
static const uint32_t      CFG_MAGIC              = 0x53524331UL; // "SRC1"
static const char         *PORTAL_AP_SSID         = "StreetRobot-Setup";
static const unsigned long POLL_MS                = 120;   // ~8 Hz HTTPS Keep-Alive
static const unsigned long WATCHDOG_MS            = 750;   // Stop if Relay silent > 0.75 s
static const unsigned long STOP_REPEAT_MS         = 250;   // Periodic safe STOP while offline
static const unsigned long WIFI_RETRY_MS          = 5000;
static const unsigned long STA_CONNECT_TIMEOUT_MS = 15000; // Fallback to portal on boot
static const unsigned long STA_LOST_PORTAL_MS     = 30000; // Fallback to portal if lost in run
static const float         MAX_LINEAR_MPS         = 0.40f;
static const float         MAX_ANGULAR_RADS       = 1.50f;

// Safe PWM GPIOs on ESP8266 (avoid boot strap pins GPIO 0, 2, 15)
static const uint8_t AUX_PINS[4] = { 4, 12, 13, 14 };
static const uint8_t PORTAL_BTN_PIN = 4; // Pull GPIO 4 -> GND at reset to force setup portal

struct SavedConfig {
  uint32_t magic;
  char ssid[33];
  char pass[65];
  char relayUrl[129];
  char robotId[33];
  char authToken[65];
  uint32_t checksum;
};

static SavedConfig g_cfg;
static BearSSL::WiFiClientSecure g_tlsClient;
static HTTPClient g_http;
static ESP8266WebServer g_server(80);
static DNSServer g_dns;

static bool g_portalMode = false;
static bool g_httpStarted = false;
static String g_pollUrl;

static unsigned long g_lastPollMs = 0;
static unsigned long g_lastOkMs = 0;
static unsigned long g_lastStopTxMs = 0;
static unsigned long g_lastWifiRetryMs = 0;
static unsigned long g_wifiLostSinceMs = 0;
static unsigned long g_lastBlinkMs = 0;
static uint8_t g_blinkStep = 0;
static bool g_ledOn = false;
static bool g_relayOk = false;
static bool g_moving = false;
static bool g_watchdogStopped = true;
static bool g_pendingRestart = false;
static unsigned long g_restartAtMs = 0;

static const char PORTAL_HEAD[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="uz"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>StreetRobot Wi-Fi Sozlash</title><style>body{margin:0;font-family:system-ui,-apple-system,sans-serif;background:#0d1117;color:#e6edf3;padding:14px}.card{max-width:440px;margin:0 auto;background:#161b22;border:1px solid #30363d;border-radius:14px;padding:16px}h2{margin:0 0 6px;font-size:19px}.sub{color:#8b949e;font-size:12px;margin-bottom:14px}label{display:block;font-size:12px;color:#8b949e;margin:10px 0 3px}input{width:100%;box-sizing:border-box;background:#0d1117;color:#e6edf3;border:1px solid #30363d;border-radius:8px;padding:10px;font-size:14px}.nets{display:flex;flex-direction:column;gap:6px;margin:8px 0 12px}.net{display:flex;justify-content:space-between;align-items:center;background:#21262d;color:#e6edf3;border:1px solid #30363d;border-radius:8px;padding:9px 11px;font-size:13px;cursor:pointer;text-align:left}.net:active{background:#1f6feb}.sig{font-size:11px;color:#7ee787;font-family:monospace}.row{display:flex;gap:8px;margin-top:12px}.btn{flex:1;padding:11px;border-radius:9px;border:1px solid #30363d;background:#21262d;color:#e6edf3;font-weight:700;font-size:14px;cursor:pointer;text-align:center;text-decoration:none}.btn.save{background:#238636;border-color:#2ea043}.btn.rst{background:#6e2220;border-color:#da3633}.pw-wrap{display:flex;gap:6px}.pw-btn{background:#21262d;color:#e6edf3;border:1px solid #30363d;border-radius:8px;padding:0 12px;cursor:pointer;font-size:12px}</style></head><body><div class="card"><h2>StreetRobot Wi-Fi Sozlash</h2><div class="sub">2.4 GHz Wi-Fi yoki telefon Hotspotni tanlang (ESP8266 5 GHz ko'rmaydi).</div>)HTML";

static const char PORTAL_TAIL[] PROGMEM = R"HTML(<script>function pick(s){document.getElementById('ssid').value=s;document.getElementById('pass').focus();}function tpw(){var p=document.getElementById('pass');p.type=p.type==='password'?'text':'password';}</script></div></body></html>)HTML";

static void setLed(bool on) {
  g_ledOn = on;
  digitalWrite(LED_BUILTIN, on ? LOW : HIGH);
}

static void sendUnoStop() {
  Serial.print(F("STOP\n"));
  g_moving = false;
  g_watchdogStopped = true;
  g_lastStopTxMs = millis();
}

static void copySafe(char *dst, size_t dstLen, const char *src) {
  if (dstLen == 0) return;
  if (!src) {
    dst[0] = '\0';
    return;
  }
  strncpy(dst, src, dstLen - 1);
  dst[dstLen - 1] = '\0';
}

static uint32_t computeChecksum(const SavedConfig &c) {
  const uint8_t *p = (const uint8_t *)&c;
  const size_t n = offsetof(SavedConfig, checksum);
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < n; i++) {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}

static void loadDefaultConfig() {
  memset(&g_cfg, 0, sizeof(g_cfg));
  g_cfg.magic = CFG_MAGIC;
  copySafe(g_cfg.ssid, sizeof(g_cfg.ssid), WIFI_SSID);
  copySafe(g_cfg.pass, sizeof(g_cfg.pass), WIFI_PASS);
  copySafe(g_cfg.relayUrl, sizeof(g_cfg.relayUrl), RELAY_BASE_URL);
  copySafe(g_cfg.robotId, sizeof(g_cfg.robotId), ROBOT_ID);
  copySafe(g_cfg.authToken, sizeof(g_cfg.authToken), RELAY_AUTH_TOKEN);
  if (g_cfg.relayUrl[0] == '\0') {
    copySafe(g_cfg.relayUrl, sizeof(g_cfg.relayUrl), "https://street-robot-relay.onrender.com");
  }
  if (g_cfg.robotId[0] == '\0') {
    copySafe(g_cfg.robotId, sizeof(g_cfg.robotId), "robot-1");
  }
  g_cfg.checksum = computeChecksum(g_cfg);
}

static bool loadConfig() {
  SavedConfig tmp;
  EEPROM.get(0, tmp);
  if (tmp.magic == CFG_MAGIC && tmp.checksum == computeChecksum(tmp) && tmp.ssid[0] != '\0') {
    g_cfg = tmp;
    if (g_cfg.relayUrl[0] == '\0') {
      copySafe(g_cfg.relayUrl, sizeof(g_cfg.relayUrl), "https://street-robot-relay.onrender.com");
    }
    if (g_cfg.robotId[0] == '\0') {
      copySafe(g_cfg.robotId, sizeof(g_cfg.robotId), "robot-1");
    }
    return true;
  }
  loadDefaultConfig();
  return false;
}

static void saveConfig() {
  g_cfg.magic = CFG_MAGIC;
  g_cfg.checksum = computeChecksum(g_cfg);
  EEPROM.put(0, g_cfg);
  EEPROM.commit();
}

static void clearConfig() {
  SavedConfig empty;
  memset(&empty, 0, sizeof(empty));
  EEPROM.put(0, empty);
  EEPROM.commit();
}

static String htmlEscape(const String &s) {
  String out;
  out.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') out += F("&amp;");
    else if (c == '<') out += F("&lt;");
    else if (c == '>') out += F("&gt;");
    else if (c == '"') out += F("&quot;");
    else if (c == '\'') out += F("&#39;");
    else out += c;
  }
  return out;
}

static String jsAttrEscape(const String &s) {
  String out;
  out.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '\\') out += F("\\\\");
    else if (c == '\'') out += F("\\'");
    else if (c == '"') out += F("&quot;");
    else if (c == '<') out += F("&lt;");
    else if (c == '>') out += F("&gt;");
    else if (c == '&') out += F("&amp;");
    else out += c;
  }
  return out;
}

static void handleAuxCmd(const char *line) {
  int ch = 0, val = 0;
  if (sscanf(line, "AUX,%d,%d", &ch, &val) == 2 && ch >= 1 && ch <= 4) {
    val = constrain(val, 0, 255);
    analogWrite(AUX_PINS[ch - 1], val);
  }
}

static void processCommand(const char *rawLine) {
  char line[128];
  strncpy(line, rawLine, sizeof(line) - 1);
  line[sizeof(line) - 1] = '\0';

  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "STOP") == 0) {
    sendUnoStop();
    return;
  }
  if (strncmp(line, "AUX,", 4) == 0) {
    handleAuxCmd(line);
    return;
  }
  if (strncmp(line, "V,", 2) == 0) {
    float vx = 0.0f, vy = 0.0f, wz = 0.0f;
    if (sscanf(line, "V,%f,%f,%f", &vx, &vy, &wz) == 3) {
      vx = constrain(vx, -MAX_LINEAR_MPS, MAX_LINEAR_MPS);
      vy = constrain(vy, -MAX_LINEAR_MPS, MAX_LINEAR_MPS);
      wz = constrain(wz, -MAX_ANGULAR_RADS, MAX_ANGULAR_RADS);
      char out[64];
      snprintf(out, sizeof(out), "V,%.3f,%.3f,%.3f\n", vx, vy, wz);
      Serial.print(out);
      g_moving = (fabs(vx) > 0.01f || fabs(vy) > 0.01f || fabs(wz) > 0.02f);
      g_watchdogStopped = !g_moving;
    }
    return;
  }
  if (strncmp(line, "K,", 2) == 0 ||
      strncmp(line, "U,", 2) == 0 ||
      strncmp(line, "P,", 2) == 0) {
    Serial.print(line);
    Serial.print('\n');
  }
}

static void resetHttp() {
  if (g_httpStarted) {
    g_http.end();
    g_httpStarted = false;
  }
}

static void buildPollUrl() {
  String base = String(g_cfg.relayUrl);
  while (base.endsWith("/")) base.remove(base.length() - 1);
  g_pollUrl = base + "/api/bridge/poll?robot_id=" + String(g_cfg.robotId);
  if (g_cfg.authToken[0] != '\0') {
    g_pollUrl += "&token=" + String(g_cfg.authToken);
  }
}

// --- Captive Portal Handlers ---
static void sendPortalRedirect() {
  g_server.sendHeader(F("Location"), F("http://192.168.4.1/"), true);
  g_server.send(302, F("text/plain"), "");
}

static void handlePortalRoot() {
  int n = WiFi.scanNetworks(false, false);

  String page;
  page.reserve(2800);
  page += FPSTR(PORTAL_HEAD);

  page += F("<div style=\"font-size:12px;font-weight:700;margin-bottom:4px\">Yaqin 2.4 GHz tarmoqlar (");
  page += String(n > 0 ? n : 0);
  page += F("):</div><div class=\"nets\">");
  if (n > 0) {
    // Simple selection sort indices by RSSI descending (max 12 shown)
    int limit = n < 12 ? n : 12;
    int idx[32];
    int total = n < 32 ? n : 32;
    for (int i = 0; i < total; i++) idx[i] = i;
    for (int i = 0; i < limit; i++) {
      int best = i;
      for (int j = i + 1; j < total; j++) {
        if (WiFi.RSSI(idx[j]) > WiFi.RSSI(idx[best])) best = j;
      }
      int t = idx[i]; idx[i] = idx[best]; idx[best] = t;
      String ssid = WiFi.SSID(idx[i]);
      if (ssid.length() == 0) continue;
      bool locked = (WiFi.encryptionType(idx[i]) != ENC_TYPE_NONE);
      page += F("<button type=\"button\" class=\"net\" onclick=\"pick('");
      page += jsAttrEscape(ssid);
      page += F("')\"><span>");
      page += htmlEscape(ssid);
      if (locked) page += F(" &#128274;");
      page += F("</span><span class=\"sig\">");
      page += String(WiFi.RSSI(idx[i]));
      page += F(" dBm</span></button>");
    }
  } else {
    page += F("<div class=\"sub\">Tarmoq topilmadi. \"Qayta Skanerlash\" ni bosing yoki SSID ni qo'lda yozing.</div>");
  }
  WiFi.scanDelete();
  page += F("</div>");

  page += F("<form method=\"POST\" action=\"/save\">");
  page += F("<label>Wi-Fi nomi (SSID)</label><input id=\"ssid\" name=\"ssid\" maxlength=\"32\" required value=\"");
  page += htmlEscape(String(g_cfg.ssid));
  page += F("\" placeholder=\"Hotspot yoki Wi-Fi nomi\">");

  page += F("<label>Wi-Fi paroli</label><div class=\"pw-wrap\"><input id=\"pass\" name=\"pass\" type=\"password\" maxlength=\"64\" value=\"\" placeholder=\"Parol (ochiq tarmoq = bo'sh)\"><button class=\"pw-btn\" type=\"button\" onclick=\"tpw()\">Ko'r</button></div>");

  page += F("<label>Relay Server URL</label><input name=\"relay\" maxlength=\"128\" value=\"");
  page += htmlEscape(String(g_cfg.relayUrl));
  page += F("\">");

  page += F("<label>Robot ID</label><input name=\"rid\" maxlength=\"32\" value=\"");
  page += htmlEscape(String(g_cfg.robotId));
  page += F("\">");

  page += F("<label>Auth Token (ixtiyoriy)</label><input name=\"tok\" type=\"password\" maxlength=\"64\" value=\"");
  page += htmlEscape(String(g_cfg.authToken));
  page += F("\" placeholder=\"bo'sh = ochiq\">");

  page += F("<div class=\"row\"><button type=\"submit\" class=\"btn save\">Saqlash va Ulash</button></div>");
  page += F("</form>");
  page += F("<div class=\"row\"><a class=\"btn\" href=\"/\">Qayta Skanerlash</a>");
  page += F("<form style=\"flex:1;margin:0\" method=\"POST\" action=\"/reset\"><button type=\"submit\" class=\"btn rst\" style=\"width:100%\">Tozalash</button></form></div>");
  page += FPSTR(PORTAL_TAIL);

  g_server.sendHeader(F("Cache-Control"), F("no-store"));
  g_server.send(200, F("text/html; charset=utf-8"), page);
}

static void handlePortalSave() {
  String ssid = g_server.arg(F("ssid"));
  ssid.trim();
  if (ssid.length() == 0) {
    g_server.send(400, F("text/html; charset=utf-8"), F("<h2>Xato: Wi-Fi nomi (SSID) bo'sh!</h2><a href=\"/\">Orqaga</a>"));
    return;
  }
  String pass = g_server.arg(F("pass"));
  String relay = g_server.arg(F("relay"));
  relay.trim();
  String rid = g_server.arg(F("rid"));
  rid.trim();
  String tok = g_server.arg(F("tok"));
  tok.trim();

  copySafe(g_cfg.ssid, sizeof(g_cfg.ssid), ssid.c_str());
  copySafe(g_cfg.pass, sizeof(g_cfg.pass), pass.c_str());
  if (relay.length() > 0) copySafe(g_cfg.relayUrl, sizeof(g_cfg.relayUrl), relay.c_str());
  if (rid.length() > 0) copySafe(g_cfg.robotId, sizeof(g_cfg.robotId), rid.c_str());
  copySafe(g_cfg.authToken, sizeof(g_cfg.authToken), tok.c_str());
  saveConfig();

  String resp;
  resp += FPSTR(PORTAL_HEAD);
  resp += F("<h3>Saqlandi! &#10004;</h3><p class=\"sub\">Plata <b>");
  resp += htmlEscape(ssid);
  resp += F("</b> tarmog'iga ulanish uchun qayta ishga tushmoqda...</p><p class=\"sub\">Agar 15 soniyada ulana olmasa, <b>StreetRobot-Setup</b> yana ochiladi.</p>");
  resp += FPSTR(PORTAL_TAIL);
  g_server.send(200, F("text/html; charset=utf-8"), resp);

  g_pendingRestart = true;
  g_restartAtMs = millis() + 900;
}

static void handlePortalReset() {
  clearConfig();
  String resp;
  resp += FPSTR(PORTAL_HEAD);
  resp += F("<h3>Sozlamalar tozalandi!</h3><p class=\"sub\">Plata qayta ishga tushmoqda...</p>");
  resp += FPSTR(PORTAL_TAIL);
  g_server.send(200, F("text/html; charset=utf-8"), resp);

  g_pendingRestart = true;
  g_restartAtMs = millis() + 900;
}

static void enterPortalMode() {
  g_portalMode = true;
  g_relayOk = false;
  resetHttp();
  sendUnoStop();

  WiFi.disconnect(true);
  delay(80);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(PORTAL_AP_SSID);

  g_dns.start(53, "*", IPAddress(192, 168, 4, 1));
  g_server.on("/", HTTP_GET, handlePortalRoot);
  g_server.on("/save", HTTP_POST, handlePortalSave);
  g_server.on("/reset", HTTP_POST, handlePortalReset);
  g_server.on("/generate_204", HTTP_GET, sendPortalRedirect);
  g_server.on("/hotspot-detect.html", HTTP_GET, sendPortalRedirect);
  g_server.on("/fwlink", HTTP_GET, sendPortalRedirect);
  g_server.onNotFound(sendPortalRedirect);
  g_server.begin();

  g_blinkStep = 0;
  g_lastBlinkMs = millis();
  setLed(true);
}

static void initAuxPins() {
  analogWriteRange(255);
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(AUX_PINS[i], OUTPUT);
    analogWrite(AUX_PINS[i], 0);
  }
}

static void pollRelay() {
  if (g_cfg.relayUrl[0] == '\0' || WiFi.status() != WL_CONNECTED) {
    g_relayOk = false;
    resetHttp();
    return;
  }

  unsigned long now = millis();
  if ((now - g_lastPollMs) < POLL_MS) return;
  g_lastPollMs = now;

  if (!g_httpStarted) {
    g_http.setReuse(true);
    g_http.setTimeout(900);
    if (!g_http.begin(g_tlsClient, g_pollUrl)) {
      g_relayOk = false;
      return;
    }
    g_httpStarted = true;
  }

  int code = g_http.GET();
  if (code == HTTP_CODE_OK) {
    String body = g_http.getString();
    int nl = body.indexOf('\n');
    String firstLine = (nl >= 0) ? body.substring(0, nl) : body;
    g_relayOk = true;
    g_lastOkMs = millis();
    processCommand(firstLine.c_str());
  } else {
    g_relayOk = false;
    resetHttp();
  }
}

static void updateLed() {
  unsigned long now = millis();
  if (g_portalMode) {
    // Double-blink: 80ms ON, 80ms OFF, 80ms ON, 600ms OFF
    static const unsigned long durations[4] = { 80, 80, 80, 600 };
    if ((now - g_lastBlinkMs) >= durations[g_blinkStep]) {
      g_lastBlinkMs = now;
      g_blinkStep = (g_blinkStep + 1) & 3;
      setLed((g_blinkStep & 1) == 0);
    }
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    if ((now - g_lastBlinkMs) >= 120) {
      g_lastBlinkMs = now;
      setLed(!g_ledOn);
    }
  } else if (g_relayOk && g_moving) {
    setLed(true);
  } else if (g_relayOk) {
    if ((now - g_lastBlinkMs) >= 700) {
      g_lastBlinkMs = now;
      setLed(!g_ledOn);
    }
  } else {
    setLed(false);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  setLed(false);

  Serial.begin(UNO_BAUD);
  delay(200);
  sendUnoStop();

  EEPROM.begin(512);
  loadConfig();

  // Hold GPIO 4 (AUX1) LOW to GND during reset to force Wi-Fi setup portal
  pinMode(PORTAL_BTN_PIN, INPUT_PULLUP);
  delay(50);
  bool forcePortal = (digitalRead(PORTAL_BTN_PIN) == LOW);

  initAuxPins();

  if (forcePortal || g_cfg.ssid[0] == '\0') {
    enterPortalMode();
    return;
  }

  buildPollUrl();
  g_tlsClient.setInsecure();
  g_tlsClient.setBufferSizes(1024, 512);

  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);
  WiFi.begin(g_cfg.ssid, g_cfg.pass);

  unsigned long startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < STA_CONNECT_TIMEOUT_MS) {
    if ((millis() - g_lastStopTxMs) >= STOP_REPEAT_MS) {
      sendUnoStop();
    }
    updateLed();
    delay(25);
    yield();
  }

  if (WiFi.status() != WL_CONNECTED) {
    enterPortalMode();
    return;
  }

  g_lastOkMs = millis();
  g_lastWifiRetryMs = g_lastOkMs;
  g_wifiLostSinceMs = 0;
  g_lastPollMs = 0;
}

void loop() {
  // Drain anything Uno sends back so UART RX buffer never stalls
  while (Serial.available() > 0) {
    Serial.read();
  }

  if (g_pendingRestart && (long)(millis() - g_restartAtMs) >= 0) {
    ESP.restart();
    return;
  }

  if (g_portalMode) {
    g_dns.processNextRequest();
    g_server.handleClient();
    if ((millis() - g_lastStopTxMs) >= STOP_REPEAT_MS) {
      sendUnoStop();
    }
    updateLed();
    yield();
    return;
  }

  unsigned long now = millis();
  if (WiFi.status() != WL_CONNECTED) {
    if (g_wifiLostSinceMs == 0) g_wifiLostSinceMs = now;
    if ((now - g_wifiLostSinceMs) >= STA_LOST_PORTAL_MS) {
      enterPortalMode();
      return;
    }
    if ((now - g_lastWifiRetryMs) >= WIFI_RETRY_MS) {
      g_lastWifiRetryMs = now;
      WiFi.disconnect();
      WiFi.begin(g_cfg.ssid, g_cfg.pass);
    }
  } else {
    g_wifiLostSinceMs = 0;
  }

  pollRelay();

  // Fail-safe watchdog: if Relay goes silent > 750 ms or Wi-Fi drops, STOP immediately
  bool expired = (millis() - g_lastOkMs) > WATCHDOG_MS;
  if (!g_relayOk || expired || WiFi.status() != WL_CONNECTED) {
    if (!g_watchdogStopped || (millis() - g_lastStopTxMs) >= STOP_REPEAT_MS) {
      sendUnoStop();
    }
  }

  updateLed();
  yield();
}
