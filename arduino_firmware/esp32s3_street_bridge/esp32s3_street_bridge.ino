/*
 * esp32s3_street_bridge.ino
 * -------------------------
 * Freenove ESP32-S3 WROOM — Dual-Bridge Motor Relay for Street Autonomous Robot
 *
 * MAVJUD SIMLAR (O'ZGARTIRILMAYDI!):
 *   - ESP32-S3 GPIO 41 (TX1) -> Arduino Uno A2 (SoftwareSerial RX @ 38400)
 *   - ESP32-S3 GND           -> Arduino Uno GND
 *
 * ALOQA (DUAL-BRIDGE):
 *   1) ASOSIY: Web Bluetooth (BLE 5.0 Nordic UART Service) — Android Chrome HTTPS dan
 *      to'g'ridan-to'g'ri ~15 ms kechikish bilan (Mixed Content / Hotspot shart emas!)
 *   2) ZAXIRA: Wi-Fi STA (Telefon Hotspot) -> HTTPS GET /api/esp32/poll (BLE uzilganda!)
 *
 * XAVFSIZLIK:
 *   - 500 ms buyruq watchdog -> Uno ga avtomatik STOP\n + Qizil IO48 LED
 *   - BLE ulanganda Uno ga bir marta H,0\n yuboradi (smartfon kompas/giroskop
 *     boshqaruvi Uno ichki MPU6050 yaw-hold bilan urishmasligi uchun)
 *   - Tezlik chegaralari: vx,vy in [-0.40, 0.40], wz in [-1.50, 1.50]
 *
 * KELAJAK MODULLARI (AUX PWM):
 *   AUX,<1..4>,<0..255>\n  -> GPIO 1 (Cho'tka), 40 (Vakuum), 42 (Qulf/Servo), 47 (Chiroq)
 *
 * LED RANG KODLARI (Onboard IO48 WS2812):
 *   - Qizil  : STOP / Watchdog / Aloqa yo'q
 *   - Ko'k   : BLE ulangan (kutish)
 *   - Yashil : BLE orqali harakatlanmoqda
 *   - Sariq  : Wi-Fi zaxira rejimi faol
 *
 * Zero external libraries required! (Built-in ESP32 Arduino core: BLE, WiFi, HTTPClient)
 */

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

#if __has_include("wifi_secrets.h")
  #include "wifi_secrets.h"
#else
  #include "wifi_secrets.example.h"
#endif

// Hardware pins (identical to esp32s3_auto_robot.ino!)
#define UNO_TX_PIN       41
#define UNO_BAUD         38400
#define STATUS_LED_PIN   2
#define RGB_LED_PIN      48

// Safe free GPIOs on Freenove ESP32-S3 WROOM (no conflict with USB 19/20, PSRAM, camera, or Uno TX 41)
static const uint8_t AUX_PINS[4] = { 1, 40, 42, 47 };

// Nordic UART Service UUIDs (must match street_robot/static/js/ble_bridge.js)
static const char *BLE_DEVICE_NAME = "StreetRobot-ESP32";
static const char *UART_SVC_UUID   = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const char *UART_RX_UUID    = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
static const char *UART_TX_UUID    = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

static const unsigned long WATCHDOG_MS    = 500;
static const unsigned long WIFI_POLL_MS   = 180;
static const float MAX_LINEAR_MPS         = 0.40f;
static const float MAX_ANGULAR_RADS       = 1.50f;

static HardwareSerial UnoSerial(1);
static BLEServer *g_bleServer = nullptr;
static BLECharacteristic *g_txChar = nullptr;
static portMUX_TYPE g_cmdMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool g_bleConnected = false;
static bool g_prevBleConnected = false;
static volatile bool g_bleNeedStop = false;
static volatile bool g_bleNeedInit = false;

static unsigned long g_lastCmdMs = 0;
static unsigned long g_lastWifiPollMs = 0;
static bool g_moving = false;
static bool g_wifiFallbackActive = false;
static bool g_watchdogStopped = true;

// Thread-safe BLE RX line buffer
static char g_bleLineBuf[128];
static size_t g_bleLineLen = 0;
static char g_pendingCmd[128];
static volatile bool g_hasPendingCmd = false;

static void setRgb(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_LED_BUILTIN
  neopixelWrite(RGB_LED_BUILTIN, r, g, b);
#else
  neopixelWrite(RGB_LED_PIN, r, g, b);
#endif
}

static void notifyBle(const char *line) {
  if (!g_bleConnected || g_txChar == nullptr) return;
  String msg = String(line) + "\n";
  g_txChar->setValue((uint8_t *)msg.c_str(), msg.length());
  g_txChar->notify();
}

static void sendUnoStop() {
  UnoSerial.print("STOP\n");
  g_moving = false;
  g_watchdogStopped = true;
}

static void handleAuxCmd(const char *line) {
  // Format: AUX,<1..4>,<0..255>
  int ch = 0, val = 0;
  if (sscanf(line, "AUX,%d,%d", &ch, &val) == 2) {
    if (ch >= 1 && ch <= 4) {
      val = constrain(val, 0, 255);
      analogWrite(AUX_PINS[ch - 1], val);
      char ack[40];
      snprintf(ack, sizeof(ack), "AUX_OK,%d,%d", ch, val);
      notifyBle(ack);
    }
  }
}

static void processCommand(const char *rawLine, bool fromWifi) {
  char line[128];
  strncpy(line, rawLine, sizeof(line) - 1);
  line[sizeof(line) - 1] = '\0';

  // Trim trailing CR/LF/spaces
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "PING") == 0) {
    notifyBle("PONG");
    return;
  }
  if (strcmp(line, "STOP") == 0) {
    sendUnoStop();
    g_lastCmdMs = millis();
    if (!fromWifi) notifyBle("STOP_OK");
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
      UnoSerial.print(out);
      g_lastCmdMs = millis();
      g_moving = (fabs(vx) > 0.01f || fabs(vy) > 0.01f || fabs(wz) > 0.02f);
      g_watchdogStopped = false;
    } else {
      notifyBle("ERR,BAD_V");
    }
    return;
  }
  // Forward allowed Uno tuning commands (H,0 / K,0 / U,0 / P,125 / ZERO / CAL)
  if (strncmp(line, "H,", 2) == 0 || strncmp(line, "K,", 2) == 0 ||
      strncmp(line, "U,", 2) == 0 || strncmp(line, "P,", 2) == 0 ||
      strcmp(line, "ZERO") == 0 || strcmp(line, "CAL") == 0) {
    UnoSerial.print(line);
    UnoSerial.print('\n');
    notifyBle("FWD_OK");
    return;
  }
  notifyBle("ERR,UNKNOWN");
}

class BridgeServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pServer) override {
    g_bleConnected = true;
    g_bleNeedInit = true;
  }
  void onDisconnect(BLEServer *pServer) override {
    g_bleConnected = false;
    g_bleNeedStop = true;
    BLEDevice::startAdvertising();
  }
};

class BridgeRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    String val = pChar->getValue();
    for (size_t i = 0; i < val.length(); i++) {
      char c = val[i];
      if (c == '\r') continue;
      if (c == '\n') {
        g_bleLineBuf[g_bleLineLen] = '\0';
        if (g_bleLineLen > 0) {
          portENTER_CRITICAL(&g_cmdMux);
          strncpy(g_pendingCmd, g_bleLineBuf, sizeof(g_pendingCmd) - 1);
          g_pendingCmd[sizeof(g_pendingCmd) - 1] = '\0';
          g_hasPendingCmd = true;
          portEXIT_CRITICAL(&g_cmdMux);
        }
        g_bleLineLen = 0;
      } else if (g_bleLineLen < sizeof(g_bleLineBuf) - 1) {
        g_bleLineBuf[g_bleLineLen++] = c;
      } else {
        g_bleLineLen = 0;
      }
    }
  }
};

static bool wifiConfigEnabled() {
  return (strlen(WIFI_SSID) > 0 && strlen(RELAY_BASE_URL) > 0);
}

static void pollWifiFallback() {
  if (!wifiConfigEnabled() || g_bleConnected) {
    g_wifiFallbackActive = false;
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    g_wifiFallbackActive = false;
    return;
  }

  unsigned long now = millis();
  if ((now - g_lastWifiPollMs) < WIFI_POLL_MS) return;
  g_lastWifiPollMs = now;

  WiFiClientSecure client;
  client.setInsecure();  // Accepts Cloudflare Tunnel / self-signed HTTPS
  HTTPClient http;
  http.setTimeout(350);

  String url = String(RELAY_BASE_URL) + "/api/esp32/poll?robot_id=" + String(ROBOT_ID);
  if (strlen(RELAY_AUTH_TOKEN) > 0) {
    url += "&token=" + String(RELAY_AUTH_TOKEN);
  }
  if (!http.begin(client, url)) return;
  int code = http.GET();
  if (code == 200) {
    String body = http.getString();
    g_wifiFallbackActive = true;
    int nl = body.indexOf('\n');
    String line = (nl >= 0) ? body.substring(0, nl) : body;
    processCommand(line.c_str(), true);
  } else {
    g_wifiFallbackActive = false;
  }
  http.end();
}

static void updateLeds() {
  if (g_watchdogStopped && !g_bleConnected && !g_wifiFallbackActive) {
    setRgb(45, 0, 0);    // Red: disconnected / stopped
  } else if (g_wifiFallbackActive && !g_bleConnected) {
    setRgb(45, 32, 0);   // Yellow: Wi-Fi HTTPS fallback active
  } else if (g_bleConnected && g_moving) {
    setRgb(0, 48, 0);    // Green: BLE driving
  } else if (g_bleConnected) {
    setRgb(0, 12, 48);   // Blue: BLE connected idle
  } else {
    setRgb(45, 0, 0);
  }
}

void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(AUX_PINS[i], OUTPUT);
    analogWrite(AUX_PINS[i], 0);
  }
  setRgb(0, 0, 35);

  Serial.begin(115200);
  UnoSerial.begin(UNO_BAUD, SERIAL_8N1, -1, UNO_TX_PIN);
  delay(300);
  sendUnoStop();

  Serial.println();
  Serial.println("=== ESP32-S3 STREET ROBOT DUAL-BRIDGE ===");
  Serial.println("UNO_TX: GPIO 41 @ 38400 -> Uno A2");

  // Init BLE 5.0 Nordic UART Service
  BLEDevice::init(BLE_DEVICE_NAME);
  g_bleServer = BLEDevice::createServer();
  g_bleServer->setCallbacks(new BridgeServerCallbacks());

  BLEService *svc = g_bleServer->createService(UART_SVC_UUID);
  g_txChar = svc->createCharacteristic(UART_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  g_txChar->addDescriptor(new BLE2902());

  BLECharacteristic *rxChar = svc->createCharacteristic(
    UART_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  rxChar->setCallbacks(new BridgeRxCallbacks());
  svc->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(UART_SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("BLE_READY: StreetRobot-ESP32");

  // Optional Wi-Fi STA fallback (only starts if wifi_secrets.h configured)
  if (wifiConfigEnabled()) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("WIFI_FALLBACK: connecting to %s...\n", WIFI_SSID);
  } else {
    Serial.println("WIFI_FALLBACK: disabled (BLE primary only)");
  }

  g_lastCmdMs = millis();
  updateLeds();
}

void loop() {
  // Handle BLE connect / disconnect transitions
  if (g_bleNeedInit) {
    g_bleNeedInit = false;
    digitalWrite(STATUS_LED_PIN, HIGH);
    // Disable Uno internal gyro yaw-hold so smartphone owns closed-loop heading
    UnoSerial.print("H,0\n");
    notifyBle("READY_BLE_STREET_BRIDGE");
    Serial.println("BLE: CONNECTED -> Uno H,0 sent");
  }
  if (g_bleNeedStop) {
    g_bleNeedStop = false;
    digitalWrite(STATUS_LED_PIN, LOW);
    sendUnoStop();
    Serial.println("BLE: DISCONNECTED -> STOP");
  }

  // Drain pending BLE command
  if (g_hasPendingCmd) {
    char cmdCopy[128];
    portENTER_CRITICAL(&g_cmdMux);
    strncpy(cmdCopy, g_pendingCmd, sizeof(cmdCopy) - 1);
    cmdCopy[sizeof(cmdCopy) - 1] = '\0';
    g_hasPendingCmd = false;
    portEXIT_CRITICAL(&g_cmdMux);
    processCommand(cmdCopy, false);
  }

  // Wi-Fi fallback poll (ONLY when BLE is disconnected)
  if (!g_bleConnected) {
    pollWifiFallback();
  }

  // Safety 500 ms watchdog -> immediate STOP
  if (!g_watchdogStopped && (millis() - g_lastCmdMs) > WATCHDOG_MS) {
    sendUnoStop();
    Serial.println("WATCHDOG: STOP");
  }

  // Allow USB Serial debug commands too
  static char dbgBuf[64];
  static uint8_t dbgLen = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      dbgBuf[dbgLen] = '\0';
      if (dbgLen > 0) processCommand(dbgBuf, false);
      dbgLen = 0;
    } else if (dbgLen < sizeof(dbgBuf) - 1) {
      dbgBuf[dbgLen++] = c;
    }
  }

  updateLeds();
  delay(8);
}
