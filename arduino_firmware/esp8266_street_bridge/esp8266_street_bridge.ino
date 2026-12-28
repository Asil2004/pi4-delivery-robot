/*
 * esp8266_street_bridge.ino
 * -------------------------
 * UNO+WiFi R3 (ATmega328P + ESP8266 + 4MB Flash + CH340G) — Single-Board Motor Bridge
 *
 * HECH QANDAY TASHQI SIM SHART EMAS! ESP8266 ichki PCB UART orqali ATmega328P ga ulangan.
 *
 * DIP KALIT SOZLAMALARI (8-position DIP switch on UNO+WiFi R3):
 *   1) ATmega328P (uno_l293d_omni.ino) yuklash ("Arduino Uno"):
 *      DIP 3, 4 = ON   |  qolganlari (1,2,5,6,7,8) = OFF
 *   2) ESP8266 (ushbu fayl) yuklash ("Generic ESP8266 Module", 4MB):
 *      DIP 5, 6, 7 = ON |  qolganlari (1,2,3,4,8) = OFF
 *   3) ISH REJIMI (ESP8266 <-> ATmega328P ichki UART @ 115200):
 *      DIP 1, 2 = ON   |  qolganlari (3,4,5,6,7,8) = OFF
 *
 * ALOQA SXEMASI:
 *   Smartfon PWA (/robot, 4G + Wi-Fi Hotspot)
 *     <-> Render HTTPS Relay (/api/robot/drive & /api/bridge/poll)
 *     <-> UNO+WiFi ichki ESP8266 (Wi-Fi STA, BearSSL HTTPS Keep-Alive ~8 Hz)
 *     <-> Ichki PCB UART @ 115200 (DIP 1,2=ON)
 *     <-> ATmega328P + L293D Shield V1
 *
 * MUHIM:
 *   - Serial (UART0) to'g'ridan-to'g'ri ATmega328P ga ulangan!
 *     Shuning uchun Serial ga HECH QACHON debug matni yozmang — faqat Uno buyruqlari!
 *   - ESP8266 da Bluetooth/BLE apparati yo'q (faqat 2.4 GHz Wi-Fi).
 *
 * KELAJAK MODULLARI (AUX PWM):
 *   AUX,<1..4>,<0..255>\n -> GPIO 4, 12, 13, 14 (boot pinlari 0, 2, 15 ga tegilmaydi)
 *
 * LED_BUILTIN (GPIO 2, active-LOW) indikatorlari:
 *   - 120 ms tez miltillash   : Wi-Fi ulanmoqda
 *   - 700 ms sekin miltillash : Wi-Fi + Relay ulangan (STOP / kutish)
 *   - Doimiy yonib turish     : Faol harakat (V,...)
 *   - O'chiq                  : Relay xato / watchdog STOP
 *
 * Zero external libraries! (Built-in ESP8266 Arduino core)
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WiFiClientSecureBearSSL.h>
#include <ESP8266HTTPClient.h>

#if __has_include("wifi_secrets.h")
  #include "wifi_secrets.h"
#else
  #include "wifi_secrets.example.h"
#endif

static const uint32_t      UNO_BAUD         = 115200;
static const unsigned long POLL_MS          = 120;    // ~8 Hz HTTPS Keep-Alive polling
static const unsigned long WATCHDOG_MS      = 750;    // Stop if Relay unreachable > 0.75 s
static const unsigned long STOP_REPEAT_MS   = 250;    // Periodic safe STOP while offline
static const unsigned long WIFI_RETRY_MS    = 5000;
static const float         MAX_LINEAR_MPS   = 0.40f;
static const float         MAX_ANGULAR_RADS = 1.50f;

// Safe PWM GPIOs on ESP8266 (avoid boot strap pins GPIO 0, 2, 15)
static const uint8_t AUX_PINS[4] = { 4, 12, 13, 14 };

static BearSSL::WiFiClientSecure g_tlsClient;
static HTTPClient g_http;
static bool g_httpStarted = false;
static String g_pollUrl;

static unsigned long g_lastPollMs = 0;
static unsigned long g_lastOkMs = 0;
static unsigned long g_lastStopTxMs = 0;
static unsigned long g_lastWifiRetryMs = 0;
static unsigned long g_lastBlinkMs = 0;
static bool g_ledOn = false;
static bool g_relayOk = false;
static bool g_moving = false;
static bool g_watchdogStopped = true;

static void setLed(bool on) {
  g_ledOn = on;
  digitalWrite(LED_BUILTIN, on ? LOW : HIGH); // Active-LOW on ESP8266
}

static void sendUnoStop() {
  Serial.print(F("STOP\n"));
  g_moving = false;
  g_watchdogStopped = true;
  g_lastStopTxMs = millis();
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
  // Forward allowed Uno tuning commands (K,0 / U,0 / P,125)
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

static void pollRelay() {
  if (strlen(WIFI_SSID) == 0 || strlen(RELAY_BASE_URL) == 0) {
    g_relayOk = false;
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    g_relayOk = false;
    resetHttp();
    return;
  }

  unsigned long now = millis();
  if ((now - g_lastPollMs) < POLL_MS) return;
  g_lastPollMs = now;

  if (!g_httpStarted) {
    g_http.setReuse(true);     // HTTP/1.1 Keep-Alive over single TLS session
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

  analogWriteRange(255);
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(AUX_PINS[i], OUTPUT);
    analogWrite(AUX_PINS[i], 0);
  }

  Serial.begin(UNO_BAUD);
  delay(250);
  sendUnoStop();

  // Build poll URL once
  g_pollUrl = String(RELAY_BASE_URL) + "/api/bridge/poll?robot_id=" + String(ROBOT_ID);
  if (strlen(RELAY_AUTH_TOKEN) > 0) {
    g_pollUrl += "&token=" + String(RELAY_AUTH_TOKEN);
  }

  // Minimize BearSSL heap buffers to prevent ESP8266 OOM
  g_tlsClient.setInsecure();
  g_tlsClient.setBufferSizes(1024, 512);

  if (strlen(WIFI_SSID) > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleepMode(WIFI_NONE_SLEEP);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    g_lastWifiRetryMs = millis();
  }

  g_lastOkMs = millis();
  g_lastPollMs = 0;
}

void loop() {
  // Drain anything Uno sends back so UART RX buffer never stalls
  while (Serial.available() > 0) {
    Serial.read();
  }

  unsigned long now = millis();

  // Periodic Wi-Fi reconnect kick if hotspot drops temporarily
  if (strlen(WIFI_SSID) > 0 && WiFi.status() != WL_CONNECTED) {
    if ((now - g_lastWifiRetryMs) >= WIFI_RETRY_MS) {
      g_lastWifiRetryMs = now;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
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
