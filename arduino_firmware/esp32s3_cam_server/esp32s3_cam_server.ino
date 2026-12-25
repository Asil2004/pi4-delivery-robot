/*
 * Freenove ESP32-S3 WROOM + TY-OV3660-75MM-V2.0 (3MP OV3660)
 * Dedicated Dual-Mode (Wi-Fi + Dual USB) High-Speed IP Camera Firmware.
 *
 * Simultaneous transports:
 *   1) Wi-Fi :80   - Auto-start Web UI, /capture, /control, /status (mDNS: esp32s3-cam.local)
 *   2) Wi-Fi :81   - Raw TCP MJPEG stream on Core 1 (TCP_NODELAY=1, direct LwIP send)
 *   3) USB UART0   - Left USB-C port (CH343, 2,000,000 baud) framed binary JPEG stream
 *   4) USB Native  - Right USB-C port (HWCDC OTG) framed binary JPEG stream
 *
 * Binary USB Frame Protocol (same for UART0 and Native HWCDC):
 *   Header (12B): [0xAA, 0x55, 'J', 'P', len_u32_le, width_u16_le, height_u16_le]
 *   Body        : len JPEG bytes
 *   Footer (2B) : [0x55, 0xAA]
 *
 * USB Text Commands (newline-terminated):
 *   USB_START | USB_STOP | USB_ONCE | INFO | SET <var> <val>
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include "SD_MMC.h"
#include "esp_camera.h"
#include "esp_http_server.h"
#include "lwip/sockets.h"
#include "soc/soc_caps.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "HWCDC.h"
#endif
#include "wifi_secrets.h"

// Exact pinout: Freenove ESP32-S3 WROOM (OV3660 DVP)
#define CAM_PIN_PWDN   -1
#define CAM_PIN_RESET  -1
#define CAM_PIN_XCLK   15
#define CAM_PIN_SIOD    4
#define CAM_PIN_SIOC    5
#define CAM_PIN_D0     11  // Y2
#define CAM_PIN_D1      9  // Y3
#define CAM_PIN_D2      8  // Y4
#define CAM_PIN_D3     10  // Y5
#define CAM_PIN_D4     12  // Y6
#define CAM_PIN_D5     18  // Y7
#define CAM_PIN_D6     17  // Y8
#define CAM_PIN_D7     16  // Y9
#define CAM_PIN_VSYNC   6
#define CAM_PIN_HREF    7
#define CAM_PIN_PCLK   13

#define STATUS_LED_PIN  2
#define UART_BAUD       2000000

// Freenove ESP32-S3 WROOM microSD slot (SD_MMC 1-bit mode)
#define SD_MMC_CLK      39
#define SD_MMC_CMD      38
#define SD_MMC_D0       40

struct CmdLineBuf {
  char data[96];
  size_t len = 0;
};

static httpd_handle_t    g_ctrlHttpd       = nullptr;
static WiFiServer        g_streamServer(81);
static TaskHandle_t      g_streamTaskH     = nullptr;
static TaskHandle_t      g_usbTaskH        = nullptr;
static SemaphoreHandle_t g_camMutex        = nullptr;
static SemaphoreHandle_t g_sdMutex         = nullptr;

static bool     g_sdOk          = false;
static uint32_t g_sdTotalMb     = 0;
static uint32_t g_sdUsedMb      = 0;
static uint32_t g_sdPhotoCount  = 0;
static uint32_t g_nextPhotoIdx  = 1;

#if SOC_USB_SERIAL_JTAG_SUPPORTED
static HWCDC g_usbCdc;
#endif

static bool g_apFallback = false;
static unsigned long g_lastStatusMs = 0;

static volatile bool     g_uartStream     = false;
static volatile bool     g_cdcStream      = false;

static volatile float    g_streamFps      = 0.0f;
static volatile float    g_captureMs      = 0.0f;
static volatile float    g_txMs           = 0.0f;
static volatile float    g_usbFps         = 0.0f;
static volatile uint32_t g_lastFrameBytes = 0;

static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="uz">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Freenove ESP32-S3 OV3660 • Wi-Fi + USB</title>
<style>
  :root { --bg:#0f1419; --card:#19212a; --line:#2a3644; --txt:#e8eef5; --muted:#93a4b8; --btn:#24303d; }
  * { box-sizing:border-box; }
  body { margin:0; font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif; background:var(--bg); color:var(--txt); padding:14px; }
  .wrap { max-width:1140px; margin:0 auto; display:grid; grid-template-columns:1fr 310px; gap:14px; }
  @media(max-width:860px){ .wrap{ grid-template-columns:1fr; } }
  .card { background:var(--card); border:1px solid var(--line); border-radius:12px; padding:14px; }
  h1 { margin:0 0 8px; font-size:18px; display:flex; align-items:center; justify-content:space-between; gap:8px; flex-wrap:wrap; }
  .badges { display:flex; gap:6px; align-items:center; }
  .badge { font-size:11px; padding:3px 8px; border-radius:999px; background:#143622; color:#7ee787; border:1px solid #238636; }
  .badge.usb { background:#172a45; color:#79c0ff; border-color:#1f6feb; }
  .badge.sd  { background:#2b2113; color:#f2cc60; border-color:#9e6a03; }
  .sd-msg { margin-top:8px; font-size:12px; color:var(--muted); word-break:break-all; }
  .sd-msg a { color:#79c0ff; text-decoration:none; }
  .video-box { position:relative; background:#000; border-radius:10px; overflow:hidden; min-height:240px; display:flex; align-items:center; justify-content:center; }
  .video-box img { width:100%; height:auto; display:block; }
  .stats { display:flex; flex-wrap:wrap; gap:10px; margin-top:10px; font-size:13px; color:var(--muted); }
  .stats b { color:var(--txt); }
  .row { margin-bottom:12px; }
  label { display:flex; justify-content:space-between; font-size:13px; color:var(--muted); margin-bottom:4px; }
  select, input[type=range] { width:100%; accent-color:#3fb950; }
  select { background:var(--btn); color:var(--txt); border:1px solid var(--line); border-radius:8px; padding:7px 9px; font-size:13px; }
  .toggles { display:flex; gap:10px; margin-bottom:12px; }
  .toggles label { background:var(--btn); border:1px solid var(--line); border-radius:8px; padding:7px 10px; flex:1; align-items:center; color:var(--txt); cursor:pointer; }
  .btns { display:flex; gap:8px; }
  button, a.btn { flex:1; text-align:center; text-decoration:none; border:1px solid var(--line); background:var(--btn); color:var(--txt); border-radius:8px; padding:9px 10px; font-size:13px; font-weight:600; cursor:pointer; }
  button.primary { background:#238636; border-color:#2ea043; }
  button:hover, a.btn:hover { filter:brightness(1.12); }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h1>
      <span>Freenove ESP32-S3 • OV3660 (3MP)</span>
      <span class="badges">
        <span class="badge sd" id="sdbadge">SD: --</span>
        <span class="badge usb" id="usbbadge">USB: idle</span>
        <span class="badge" id="state">LIVE</span>
      </span>
    </h1>
    <div class="video-box">
      <img id="stream" alt="ESP32-S3 OV3660 Live Stream">
    </div>
    <div class="stats">
      <span>Wi-Fi FPS: <b id="fps">--</b></span>
      <span>USB FPS: <b id="ufps">--</b></span>
      <span>Kadr: <b id="kb">--</b></span>
      <span>Sensor: <b id="capms">--</b></span>
      <span>Wi-Fi TX: <b id="txms">--</b></span>
      <span>RSSI: <b id="rssi">--</b></span>
      <span>PSRAM: <b id="psram">--</b></span>
      <span>IP: <b id="ip">--</b></span>
    </div>
  </div>
  <div class="card">
    <div class="row">
      <label><span>O‘lcham (Resolution)</span></label>
      <select id="framesize">
        <option value="10">VGA 640×480 (Eng tez)</option>
        <option value="11">SVGA 800×600</option>
        <option value="12">XGA 1024×768</option>
        <option value="13">HD 1280×720 (Tavsiya)</option>
        <option value="15">UXGA 1600×1200</option>
        <option value="16">FHD 1920×1080</option>
        <option value="19">3MP QXGA 2048×1536</option>
      </select>
    </div>
    <div class="row">
      <label><span>JPEG sifati (past = tiniqroq)</span><b id="v_quality">12</b></label>
      <input type="range" id="quality" min="6" max="28" value="12">
    </div>
    <div class="row">
      <label><span>Yorug‘lik (Brightness)</span><b id="v_brightness">1</b></label>
      <input type="range" id="brightness" min="-2" max="2" value="1">
    </div>
    <div class="row">
      <label><span>Kontrast (Contrast)</span><b id="v_contrast">1</b></label>
      <input type="range" id="contrast" min="-2" max="2" value="1">
    </div>
    <div class="row">
      <label><span>To‘yinganlik (Saturation)</span><b id="v_saturation">-1</b></label>
      <input type="range" id="saturation" min="-2" max="2" value="-1">
    </div>
    <div class="row">
      <label><span>Aniqlik (Sharpness)</span><b id="v_sharpness">1</b></label>
      <input type="range" id="sharpness" min="-2" max="2" value="1">
    </div>
    <div class="toggles">
      <label><span>V-Flip</span><input type="checkbox" id="vflip" checked></label>
      <label><span>H-Mirror</span><input type="checkbox" id="hmirror"></label>
    </div>
    <div class="btns">
      <a class="btn" id="snap" href="/capture" target="_blank">Rasm olish</a>
      <button class="primary" id="toggle">To‘xtatish</button>
    </div>
    <div class="btns" style="margin-top:8px">
      <button id="sdsave">SD ga saqlash</button>
    </div>
    <div class="sd-msg" id="sdmsg"></div>
  </div>
</div>
<script>
const streamUrl = `http://${location.hostname}:81/stream`;
const img = document.getElementById('stream');
const stateEl = document.getElementById('state');
const toggleBtn = document.getElementById('toggle');
let playing = true;

function startStream(){ img.src = streamUrl + '?t=' + Date.now(); playing = true; toggleBtn.textContent = 'To‘xtatish'; stateEl.textContent = 'LIVE'; }
function stopStream(){ img.src = ''; playing = false; toggleBtn.textContent = 'Davom ettirish'; stateEl.textContent = 'PAUZA'; }
toggleBtn.onclick = () => playing ? stopStream() : startStream();

document.getElementById('sdsave').onclick = async () => {
  const msg = document.getElementById('sdmsg');
  msg.textContent = 'Saqlanmoqda...';
  try {
    const r = await fetch('/sd/save');
    const j = await r.json();
    if (j.ok) {
      msg.innerHTML = `Saqlandi: <a href="/sd/file?name=${encodeURIComponent(j.name)}" target="_blank">${j.name}</a> (${(j.bytes/1024).toFixed(1)} KB)`;
      pollStatus();
    } else {
      msg.textContent = 'Xato: ' + (j.error || 'SD save failed');
    }
  } catch (e) {
    msg.textContent = 'SD xatosi: ' + e;
  }
};

function setCtrl(k, v){
  fetch(`/control?var=${encodeURIComponent(k)}&val=${encodeURIComponent(v)}`).catch(()=>{});
}

document.getElementById('framesize').onchange = e => setCtrl('framesize', e.target.value);
['quality','brightness','contrast','saturation','sharpness'].forEach(k => {
  const el = document.getElementById(k);
  const out = document.getElementById('v_' + k);
  el.oninput = () => out.textContent = el.value;
  el.onchange = () => setCtrl(k, el.value);
});
['vflip','hmirror'].forEach(k => {
  document.getElementById(k).onchange = e => setCtrl(k, e.target.checked ? 1 : 0);
});

async function pollStatus(){
  try {
    const r = await fetch('/status');
    const s = await r.json();
    document.getElementById('fps').textContent = s.fps.toFixed(1);
    document.getElementById('ufps').textContent = s.usb_fps.toFixed(1);
    document.getElementById('kb').textContent = (s.frame_bytes / 1024).toFixed(1) + ' KB';
    document.getElementById('capms').textContent = s.capture_ms.toFixed(1) + ' ms';
    document.getElementById('txms').textContent = s.tx_ms.toFixed(1) + ' ms';
    document.getElementById('rssi').textContent = s.rssi + ' dBm';
    document.getElementById('psram').textContent = (s.free_psram / (1024*1024)).toFixed(2) + ' MB';
    document.getElementById('ip').textContent = s.ip;
    const usbActive = s.usb_uart_active || s.usb_cdc_active;
    const ub = document.getElementById('usbbadge');
    ub.textContent = usbActive
      ? ('USB: ' + (s.usb_cdc_active ? 'OTG' : 'UART') + ' ' + s.usb_fps.toFixed(1) + ' FPS')
      : 'USB: idle';
    const sb = document.getElementById('sdbadge');
    sb.textContent = s.sd_ok
      ? `SD: ${s.sd_photos} foto (${s.sd_used_mb}/${s.sd_total_mb} MB)`
      : 'SD: yo‘q';
    if (document.activeElement !== document.getElementById('framesize')) {
      document.getElementById('framesize').value = String(s.framesize);
    }
    ['quality','brightness','contrast','saturation','sharpness'].forEach(k => {
      const el = document.getElementById(k);
      if (document.activeElement !== el && s[k] !== undefined) {
        el.value = s[k];
        document.getElementById('v_' + k).textContent = s[k];
      }
    });
    if (s.vflip !== undefined) document.getElementById('vflip').checked = !!s.vflip;
    if (s.hmirror !== undefined) document.getElementById('hmirror').checked = !!s.hmirror;
  } catch (e) {}
}

startStream();
pollStatus();
setInterval(pollStatus, 1500);
</script>
</body>
</html>)rawliteral";

static void printNetworkInfo(Stream &out) {
  if (!g_apFallback && WiFi.status() == WL_CONNECTED) {
    String ip = WiFi.localIP().toString();
    out.println("WIFI_MODE: STA");
    out.printf("WIFI_SSID: %s\n", WIFI_SSID);
    out.printf("WIFI_RSSI: %d dBm\n", WiFi.RSSI());
    out.printf("WIFI_IP: %s\n", ip.c_str());
    out.printf("WEB_UI: http://%s\n", ip.c_str());
    out.printf("STREAM_URL: http://%s:81/stream\n", ip.c_str());
    out.printf("CAPTURE_URL: http://%s/capture\n", ip.c_str());
    out.printf("STATUS_URL: http://%s/status\n", ip.c_str());
    out.println("MDNS_URL: http://esp32s3-cam.local");
    out.printf("UART_BAUD: %d\n", UART_BAUD);
  } else if (g_apFallback) {
    String ip = WiFi.softAPIP().toString();
    out.println("WIFI_MODE: AP_FALLBACK");
    out.printf("AP_SSID: %s\n", AP_FALLBACK_SSID);
    out.printf("WIFI_IP: %s\n", ip.c_str());
    out.printf("WEB_UI: http://%s\n", ip.c_str());
    out.printf("STREAM_URL: http://%s:81/stream\n", ip.c_str());
    out.printf("CAPTURE_URL: http://%s/capture\n", ip.c_str());
    out.printf("STATUS_URL: http://%s/status\n", ip.c_str());
    out.printf("UART_BAUD: %d\n", UART_BAUD);
  } else {
    out.println("WIFI_MODE: DISCONNECTED");
  }
}

static int applyCameraControl(const char *var, int val) {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return -1;

  int ret = -2;
  if (g_camMutex) xSemaphoreTake(g_camMutex, pdMS_TO_TICKS(500));

  if (!strcmp(var, "framesize"))       ret = s->set_framesize(s, (framesize_t)val);
  else if (!strcmp(var, "quality"))    ret = s->set_quality(s, constrain(val, 4, 63));
  else if (!strcmp(var, "brightness")) ret = s->set_brightness(s, constrain(val, -2, 2));
  else if (!strcmp(var, "contrast"))   ret = s->set_contrast(s, constrain(val, -2, 2));
  else if (!strcmp(var, "saturation")) ret = s->set_saturation(s, constrain(val, -2, 2));
  else if (!strcmp(var, "sharpness"))  ret = s->set_sharpness(s, constrain(val, -2, 2));
  else if (!strcmp(var, "vflip"))      ret = s->set_vflip(s, val ? 1 : 0);
  else if (!strcmp(var, "hmirror"))    ret = s->set_hmirror(s, val ? 1 : 0);
  else if (!strcmp(var, "denoise"))    ret = s->set_denoise(s, val ? 1 : 0);
  else if (!strcmp(var, "aec2"))       ret = s->set_aec2(s, val ? 1 : 0);
  else if (!strcmp(var, "lenc"))       ret = s->set_lenc(s, val ? 1 : 0);

  if (g_camMutex) xSemaphoreGive(g_camMutex);
  return ret;
}

static bool sendUsbFrame(Stream &port, const camera_fb_t *fb) {
  uint8_t hdr[12];
  uint32_t len = (uint32_t)fb->len;
  uint16_t w = (uint16_t)fb->width;
  uint16_t h = (uint16_t)fb->height;

  hdr[0]  = 0xAA;
  hdr[1]  = 0x55;
  hdr[2]  = 'J';
  hdr[3]  = 'P';
  hdr[4]  = (uint8_t)(len & 0xFF);
  hdr[5]  = (uint8_t)((len >> 8) & 0xFF);
  hdr[6]  = (uint8_t)((len >> 16) & 0xFF);
  hdr[7]  = (uint8_t)((len >> 24) & 0xFF);
  hdr[8]  = (uint8_t)(w & 0xFF);
  hdr[9]  = (uint8_t)((w >> 8) & 0xFF);
  hdr[10] = (uint8_t)(h & 0xFF);
  hdr[11] = (uint8_t)((h >> 8) & 0xFF);

  if (port.write(hdr, sizeof(hdr)) != sizeof(hdr)) {
    return false;
  }
  size_t sent = 0;
  while (sent < fb->len) {
    size_t chunk = fb->len - sent;
    if (chunk > 4096) chunk = 4096;
    size_t n = port.write(fb->buf + sent, chunk);
    if (n == 0) {
      return false;
    }
    sent += n;
  }
  const uint8_t ftr[2] = { 0x55, 0xAA };
  return (port.write(ftr, sizeof(ftr)) == sizeof(ftr));
}

static void scanSdPhotosLocked() {
  uint32_t count = 0;
  uint32_t maxIdx = 0;
  File dir = SD_MMC.open("/photos");
  if (dir && dir.isDirectory()) {
    File f = dir.openNextFile();
    while (f) {
      if (!f.isDirectory()) {
        const char *nm = f.name();
        const char *base = strrchr(nm, '/');
        base = base ? (base + 1) : nm;
        size_t len = strlen(base);
        if (len > 4 && strcasecmp(base + len - 4, ".jpg") == 0) {
          count++;
          unsigned idx = 0;
          if (sscanf(base, "img_%u.jpg", &idx) == 1 && idx > maxIdx) {
            maxIdx = idx;
          }
        }
      }
      f.close();
      f = dir.openNextFile();
    }
    dir.close();
  }
  g_sdPhotoCount = count;
  g_nextPhotoIdx = maxIdx + 1;
}

static bool initSdCard() {
  g_sdMutex = xSemaphoreCreateMutex();
  SD_MMC.setPins(SD_MMC_CLK, SD_MMC_CMD, SD_MMC_D0);

  if (!SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT)) {
    Serial.println("SD_INIT: retrying at probing freq...");
    if (!SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_PROBING)) {
      Serial.println("SD_INIT: FAIL (mount failed)");
      g_sdOk = false;
      return false;
    }
  }

  uint8_t cardType = SD_MMC.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("SD_INIT: FAIL (no card)");
    g_sdOk = false;
    return false;
  }

  if (!SD_MMC.exists("/photos")) {
    SD_MMC.mkdir("/photos");
  }

  g_sdTotalMb = (uint32_t)(SD_MMC.totalBytes() / (1024ULL * 1024ULL));
  g_sdUsedMb  = (uint32_t)(SD_MMC.usedBytes() / (1024ULL * 1024ULL));
  scanSdPhotosLocked();
  g_sdOk = true;

  Serial.printf("SD_INIT: OK (type=%u, size_mb=%u, total_mb=%u, used_mb=%u, photos=%u)\n",
                (unsigned)cardType,
                (unsigned)(SD_MMC.cardSize() / (1024ULL * 1024ULL)),
                (unsigned)g_sdTotalMb,
                (unsigned)g_sdUsedMb,
                (unsigned)g_sdPhotoCount);
  return true;
}

static bool savePhotoToSd(char *outName, size_t outNameLen, size_t *outBytes) {
  if (!g_sdOk) return false;
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return false;

  bool ok = false;
  size_t len = fb->len;

  if (g_sdMutex) xSemaphoreTake(g_sdMutex, pdMS_TO_TICKS(3000));
  char fname[32];
  char fullPath[48];
  snprintf(fname, sizeof(fname), "img_%04u.jpg", (unsigned)g_nextPhotoIdx);
  snprintf(fullPath, sizeof(fullPath), "/photos/%s", fname);

  File f = SD_MMC.open(fullPath, FILE_WRITE);
  if (f) {
    size_t written = f.write(fb->buf, fb->len);
    f.flush();
    f.close();
    if (written == fb->len) {
      ok = true;
      g_nextPhotoIdx++;
      g_sdPhotoCount++;
      g_sdUsedMb = (uint32_t)(SD_MMC.usedBytes() / (1024ULL * 1024ULL));
      if (outName && outNameLen > 0) {
        strncpy(outName, fname, outNameLen - 1);
        outName[outNameLen - 1] = '\0';
      }
      if (outBytes) *outBytes = len;
    }
  }
  if (g_sdMutex) xSemaphoreGive(g_sdMutex);

  esp_camera_fb_return(fb);
  return ok;
}

static bool isSafeSdFilename(const char *name) {
  if (!name || name[0] == '\0' || strlen(name) > 64) return false;
  if (strstr(name, "..") != nullptr) return false;
  for (size_t i = 0; name[i] != '\0'; ++i) {
    char c = name[i];
    bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
    if (!ok) return false;
  }
  return true;
}

static esp_err_t sdSaveHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  if (!g_sdOk) {
    const char *err = "{\"ok\":false,\"error\":\"SD card not mounted\"}";
    return httpd_resp_send(req, err, strlen(err));
  }

  char name[32] = {};
  size_t bytes = 0;
  char resp[192];
  if (savePhotoToSd(name, sizeof(name), &bytes)) {
    int n = snprintf(resp, sizeof(resp),
                     "{\"ok\":true,\"name\":\"%s\",\"path\":\"/photos/%s\",\"bytes\":%u,\"photos\":%u}",
                     name, name, (unsigned)bytes, (unsigned)g_sdPhotoCount);
    return httpd_resp_send(req, resp, n);
  }
  const char *err = "{\"ok\":false,\"error\":\"Write failed\"}";
  return httpd_resp_send(req, err, strlen(err));
}

static esp_err_t sdListHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  if (!g_sdOk) {
    return httpd_resp_send(req, "[]", 2);
  }

  String json = "[";
  int count = 0;
  if (g_sdMutex) xSemaphoreTake(g_sdMutex, pdMS_TO_TICKS(2000));
  File dir = SD_MMC.open("/photos");
  if (dir && dir.isDirectory()) {
    File f = dir.openNextFile();
    while (f && count < 30) {
      if (!f.isDirectory()) {
        const char *nm = f.name();
        const char *base = strrchr(nm, '/');
        base = base ? (base + 1) : nm;
        size_t len = strlen(base);
        if (len > 4 && strcasecmp(base + len - 4, ".jpg") == 0) {
          if (count > 0) json += ",";
          json += "{\"name\":\"";
          json += base;
          json += "\",\"bytes\":";
          json += (unsigned)f.size();
          json += "}";
          count++;
        }
      }
      f.close();
      f = dir.openNextFile();
    }
    dir.close();
  }
  if (g_sdMutex) xSemaphoreGive(g_sdMutex);
  json += "]";
  return httpd_resp_send(req, json.c_str(), json.length());
}

static esp_err_t sdFileHandler(httpd_req_t *req) {
  char query[128] = {};
  char name[68] = {};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "name", name, sizeof(name)) != ESP_OK ||
      !isSafeSdFilename(name)) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid name");
    return ESP_FAIL;
  }
  if (!g_sdOk) {
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "SD not mounted");
    return ESP_FAIL;
  }

  char fullPath[84];
  snprintf(fullPath, sizeof(fullPath), "/photos/%s", name);

  if (g_sdMutex) xSemaphoreTake(g_sdMutex, pdMS_TO_TICKS(3000));
  File f = SD_MMC.open(fullPath, FILE_READ);
  if (!f || f.isDirectory()) {
    if (f) f.close();
    if (g_sdMutex) xSemaphoreGive(g_sdMutex);
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "File not found");
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  uint8_t buf[4096];
  esp_err_t res = ESP_OK;
  while (f.available() > 0) {
    size_t n = f.read(buf, sizeof(buf));
    if (n == 0) break;
    res = httpd_resp_send_chunk(req, (const char *)buf, (ssize_t)n);
    if (res != ESP_OK) break;
  }
  f.close();
  if (g_sdMutex) xSemaphoreGive(g_sdMutex);

  if (res == ESP_OK) {
    res = httpd_resp_send_chunk(req, nullptr, 0);
  }
  return res;
}

static void handleUsbCommand(Stream &port, bool isCdc, const char *line) {
  if (!strcmp(line, "USB_START")) {
    if (isCdc) g_cdcStream = true;
    else       g_uartStream = true;
    return;
  }
  if (!strcmp(line, "USB_STOP")) {
    if (isCdc) g_cdcStream = false;
    else       g_uartStream = false;
    port.println("USB_STOPPED");
    return;
  }
  if (!strcmp(line, "SD_SAVE")) {
    char name[32] = {};
    size_t bytes = 0;
    bool ok = savePhotoToSd(name, sizeof(name), &bytes);
    if (isCdc ? !g_cdcStream : !g_uartStream) {
      if (ok) port.printf("SD_SAVED %s %u\n", name, (unsigned)bytes);
      else    port.println("SD_ERR");
    }
    return;
  }
  if (!strcmp(line, "USB_ONCE")) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) {
      sendUsbFrame(port, fb);
      g_lastFrameBytes = (uint32_t)fb->len;
      esp_camera_fb_return(fb);
    } else {
      port.println("ERR_FB");
    }
    return;
  }
  if (!strcmp(line, "INFO") || !strcmp(line, "i") || !strcmp(line, "I")) {
    if (isCdc ? !g_cdcStream : !g_uartStream) {
      printNetworkInfo(port);
    }
    return;
  }
  if (!strncmp(line, "SET ", 4)) {
    char var[32] = {};
    int val = 0;
    if (sscanf(line + 4, "%31s %d", var, &val) == 2) {
      int r = applyCameraControl(var, val);
      if (isCdc ? !g_cdcStream : !g_uartStream) {
        port.println(r == 0 ? "OK" : "ERR");
      }
    } else if (isCdc ? !g_cdcStream : !g_uartStream) {
      port.println("ERR_FMT");
    }
  }
}

static void pollUsbCommands(Stream &port, bool isCdc, CmdLineBuf &buf) {
  while (port.available() > 0) {
    int c = port.read();
    if (c < 0) break;
    if (c == '\r') continue;
    if (c == '\n') {
      buf.data[buf.len] = '\0';
      if (buf.len > 0) {
        handleUsbCommand(port, isCdc, buf.data);
      }
      buf.len = 0;
    } else if (buf.len + 1 < sizeof(buf.data)) {
      buf.data[buf.len++] = (char)c;
    } else {
      buf.len = 0;
    }
  }
}

static void usbStreamTask(void *pv) {
  (void)pv;
  CmdLineBuf uartBuf;
  CmdLineBuf cdcBuf;
  int64_t prevFrameUs = 0;
  unsigned long cdcDisconnectedAtMs = 0;

  while (true) {
    pollUsbCommands(Serial, false, uartBuf);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    bool cdcNow = g_usbCdc.isConnected();
    if (cdcNow) {
      cdcDisconnectedAtMs = 0;
      pollUsbCommands(g_usbCdc, true, cdcBuf);
    } else if (g_cdcStream) {
      if (cdcDisconnectedAtMs == 0) {
        cdcDisconnectedAtMs = millis();
      } else if ((millis() - cdcDisconnectedAtMs) > 1500) {
        g_cdcStream = false;
        cdcDisconnectedAtMs = 0;
      }
    }
    bool cdcActive = g_cdcStream && cdcNow;
#else
    bool cdcActive = false;
#endif
    bool uartActive = g_uartStream;

    if (!uartActive && !cdcActive) {
      g_usbFps = 0.0f;
      prevFrameUs = 0;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }

    if (uartActive) {
      sendUsbFrame(Serial, fb);
    }
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    if (cdcActive && g_usbCdc.isConnected()) {
      sendUsbFrame(g_usbCdc, fb);
    }
#endif

    uint32_t frameBytes = (uint32_t)fb->len;
    esp_camera_fb_return(fb);
    g_lastFrameBytes = frameBytes;

    int64_t nowUs = esp_timer_get_time();
    if (prevFrameUs > 0) {
      int64_t dtUs = nowUs - prevFrameUs;
      if (dtUs > 1000) {
        float instFps = 1000000.0f / (float)dtUs;
        g_usbFps = (g_usbFps <= 0.1f) ? instFps : (g_usbFps * 0.75f + instFps * 0.25f);
      }
    }
    prevFrameUs = nowUs;
    taskYIELD();
  }
}

static bool writeAllFd(int fd, const uint8_t *buf, size_t len) {
  if (fd < 0) return false;
  size_t sent = 0;
  unsigned long lastProgressMs = millis();

  while (sent < len) {
    size_t chunk = (len - sent > 2872) ? 2872 : (len - sent);
    ssize_t n = send(fd, buf + sent, chunk, 0);
    if (n > 0) {
      sent += (size_t)n;
      lastProgressMs = millis();
    } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      if ((millis() - lastProgressMs) > 6000) {
        return false;
      }
      vTaskDelay(pdMS_TO_TICKS(1));
    } else {
      return false;
    }
  }
  return true;
}

static bool readHttpHeaders(WiFiClient &client, uint32_t timeoutMs) {
  unsigned long t0 = millis();
  int state = 0;
  while ((millis() - t0) < timeoutMs && client.connected()) {
    if (!client.available()) {
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }
    int c = client.read();
    if (c < 0) continue;
    if (c == '\r' && (state == 0 || state == 2)) state++;
    else if (c == '\n' && (state == 1 || state == 3)) state++;
    else state = (c == '\r') ? 1 : 0;
    if (state == 4) return true;
  }
  return true;
}

static void streamTask(void *pv) {
  (void)pv;
  static const int MAX_WIFI_CLIENTS = 2;
  static const char HTTP_HDR[] =
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
      "Access-Control-Allow-Origin: *\r\n"
      "Cache-Control: no-store\r\n"
      "Connection: close\r\n"
      "\r\n";

  WiFiClient clients[MAX_WIFI_CLIENTS];
  char partHdr[128];
  int64_t prevFrameUs = 0;

  while (true) {
    // Accept any new client into a free slot (only replace slot 0 if full)
    if (g_streamServer.hasClient()) {
      WiFiClient next = g_streamServer.accept();
      if (next) {
        next.setNoDelay(true);
        int fd = next.fd();
        if (fd >= 0) {
          struct timeval tv = { 5, 0 };
          setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        }
        readHttpHeaders(next, 1000);
        if (!writeAllFd(fd, (const uint8_t *)HTTP_HDR, strlen(HTTP_HDR))) {
          next.stop();
        } else {
          int slot = -1;
          for (int i = 0; i < MAX_WIFI_CLIENTS; ++i) {
            if (!clients[i] || !clients[i].connected()) {
              slot = i;
              break;
            }
          }
          if (slot < 0) {
            slot = 0;
            clients[slot].stop();
          }
          clients[slot] = next;
          if (prevFrameUs == 0) {
            prevFrameUs = esp_timer_get_time();
          }
        }
      }
    }

    int activeCount = 0;
    for (int i = 0; i < MAX_WIFI_CLIENTS; ++i) {
      if (clients[i] && clients[i].connected() && clients[i].fd() >= 0) {
        activeCount++;
      } else if (clients[i]) {
        clients[i].stop();
      }
    }

    if (activeCount == 0) {
      g_streamFps = 0.0f;
      prevFrameUs = 0;
      vTaskDelay(pdMS_TO_TICKS(15));
      continue;
    }

    int64_t t0 = esp_timer_get_time();
    camera_fb_t *fb = esp_camera_fb_get();
    int64_t t1 = esp_timer_get_time();

    if (!fb) {
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }

    int hlen = snprintf(partHdr, sizeof(partHdr),
                        "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                        (unsigned)fb->len);

    bool anyOk = false;
    for (int i = 0; i < MAX_WIFI_CLIENTS; ++i) {
      if (!clients[i] || !clients[i].connected()) continue;
      int fd = clients[i].fd();
      if (fd < 0) {
        clients[i].stop();
        continue;
      }
      bool ok = writeAllFd(fd, (const uint8_t *)partHdr, (size_t)hlen) &&
                writeAllFd(fd, fb->buf, fb->len);
      if (ok) {
        anyOk = true;
      } else {
        clients[i].stop();
      }
    }

    int64_t t2 = esp_timer_get_time();
    uint32_t frameBytes = (uint32_t)fb->len;
    esp_camera_fb_return(fb);

    if (anyOk) {
      float capMs = (float)(t1 - t0) / 1000.0f;
      float txMs  = (float)(t2 - t1) / 1000.0f;
      g_captureMs = (g_captureMs <= 0.01f) ? capMs : (g_captureMs * 0.7f + capMs * 0.3f);
      g_txMs      = (g_txMs <= 0.01f)      ? txMs  : (g_txMs * 0.7f + txMs * 0.3f);

      if (prevFrameUs > 0) {
        int64_t dtUs = t2 - prevFrameUs;
        if (dtUs > 1000) {
          float instFps = 1000000.0f / (float)dtUs;
          g_streamFps = (g_streamFps <= 0.1f) ? instFps : (g_streamFps * 0.75f + instFps * 0.25f);
        }
      }
      prevFrameUs = t2;
      g_lastFrameBytes = frameBytes;
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, strlen(INDEX_HTML));
}

static esp_err_t captureHandler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  g_lastFrameBytes = (uint32_t)fb->len;
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=ov3660_capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t controlHandler(httpd_req_t *req) {
  char query[128] = {};
  char var[32] = {};
  char valStr[32] = {};

  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(query, "val", valStr, sizeof(valStr)) != ESP_OK) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing var/val");
    return ESP_FAIL;
  }

  int ret = applyCameraControl(var, atoi(valStr));
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  if (ret == -2) {
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Unknown var");
    return ESP_FAIL;
  }
  if (ret != 0) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  return httpd_resp_send(req, "OK", 2);
}

static esp_err_t statusHandler(httpd_req_t *req) {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  String ip = g_apFallback ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  int rssi = g_apFallback ? 0 : WiFi.RSSI();

  char json[640];
  int n = snprintf(
      json, sizeof(json),
      "{\"sensor\":\"OV3660\",\"board\":\"Freenove ESP32-S3 WROOM\","
      "\"framesize\":%d,\"quality\":%d,\"brightness\":%d,\"contrast\":%d,"
      "\"saturation\":%d,\"sharpness\":%d,\"vflip\":%d,\"hmirror\":%d,"
      "\"fps\":%.2f,\"usb_fps\":%.2f,\"usb_uart_active\":%s,\"usb_cdc_active\":%s,"
      "\"uart_baud\":%d,\"capture_ms\":%.2f,\"tx_ms\":%.2f,"
      "\"frame_bytes\":%u,\"rssi\":%d,\"free_psram\":%u,"
      "\"sd_ok\":%s,\"sd_total_mb\":%u,\"sd_used_mb\":%u,\"sd_photos\":%u,\"ip\":\"%s\"}",
      (int)s->status.framesize,
      (int)s->status.quality,
      (int)s->status.brightness,
      (int)s->status.contrast,
      (int)s->status.saturation,
      (int)s->status.sharpness,
      (int)s->status.vflip,
      (int)s->status.hmirror,
      (double)g_streamFps,
      (double)g_usbFps,
      g_uartStream ? "true" : "false",
      g_cdcStream ? "true" : "false",
      UART_BAUD,
      (double)g_captureMs,
      (double)g_txMs,
      (unsigned)g_lastFrameBytes,
      rssi,
      (unsigned)ESP.getFreePsram(),
      g_sdOk ? "true" : "false",
      (unsigned)g_sdTotalMb,
      (unsigned)g_sdUsedMb,
      (unsigned)g_sdPhotoCount,
      ip.c_str());

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, json, n);
}

static bool startServers() {
  httpd_config_t ctrlCfg = HTTPD_DEFAULT_CONFIG();
  ctrlCfg.server_port = 80;
  ctrlCfg.ctrl_port = 32768;
  ctrlCfg.stack_size = 8192;
  ctrlCfg.max_uri_handlers = 12;
  ctrlCfg.lru_purge_enable = true;

  httpd_uri_t indexUri   = { "/",        HTTP_GET, indexHandler,   nullptr };
  httpd_uri_t captureUri = { "/capture", HTTP_GET, captureHandler, nullptr };
  httpd_uri_t controlUri = { "/control", HTTP_GET, controlHandler, nullptr };
  httpd_uri_t statusUri  = { "/status",  HTTP_GET, statusHandler,  nullptr };
  httpd_uri_t sdSaveUri  = { "/sd/save", HTTP_GET, sdSaveHandler,  nullptr };
  httpd_uri_t sdListUri  = { "/sd/list", HTTP_GET, sdListHandler,  nullptr };
  httpd_uri_t sdFileUri  = { "/sd/file", HTTP_GET, sdFileHandler,  nullptr };

  if (httpd_start(&g_ctrlHttpd, &ctrlCfg) != ESP_OK) {
    Serial.println("HTTPD_CTRL: FAIL");
    return false;
  }
  httpd_register_uri_handler(g_ctrlHttpd, &indexUri);
  httpd_register_uri_handler(g_ctrlHttpd, &captureUri);
  httpd_register_uri_handler(g_ctrlHttpd, &controlUri);
  httpd_register_uri_handler(g_ctrlHttpd, &statusUri);
  httpd_register_uri_handler(g_ctrlHttpd, &sdSaveUri);
  httpd_register_uri_handler(g_ctrlHttpd, &sdListUri);
  httpd_register_uri_handler(g_ctrlHttpd, &sdFileUri);

  g_streamServer.begin();
  xTaskCreatePinnedToCore(streamTask,    "mjpeg_wifi", 8192, nullptr, 2, &g_streamTaskH, 1);
  xTaskCreatePinnedToCore(usbStreamTask, "mjpeg_usb",  6144, nullptr, 2, &g_usbTaskH,    1);
  return true;
}

static bool initOv3660() {
  camera_config_t config = {};
  config.ledc_channel     = LEDC_CHANNEL_0;
  config.ledc_timer       = LEDC_TIMER_0;
  config.pin_d0           = CAM_PIN_D0;
  config.pin_d1           = CAM_PIN_D1;
  config.pin_d2           = CAM_PIN_D2;
  config.pin_d3           = CAM_PIN_D3;
  config.pin_d4           = CAM_PIN_D4;
  config.pin_d5           = CAM_PIN_D5;
  config.pin_d6           = CAM_PIN_D6;
  config.pin_d7           = CAM_PIN_D7;
  config.pin_xclk         = CAM_PIN_XCLK;
  config.pin_pclk         = CAM_PIN_PCLK;
  config.pin_vsync        = CAM_PIN_VSYNC;
  config.pin_href         = CAM_PIN_HREF;
  config.pin_sccb_sda     = CAM_PIN_SIOD;
  config.pin_sccb_scl     = CAM_PIN_SIOC;
  config.pin_pwdn         = CAM_PIN_PWDN;
  config.pin_reset        = CAM_PIN_RESET;
  config.xclk_freq_hz     = 20000000;
  config.pixel_format     = PIXFORMAT_JPEG;
  config.frame_size       = FRAMESIZE_QXGA;  // Allocate PSRAM up to 3MP (2048x1536)
  config.jpeg_quality     = 12;
  config.fb_count         = 2;               // Dual buffer in 8MB OPI PSRAM
  config.fb_location      = CAMERA_FB_IN_PSRAM;
  config.grab_mode        = CAMERA_GRAB_LATEST;
  config.sccb_i2c_port    = 0;
  config.jpeg_buffer_size = 0;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("CAMERA_INIT: FAIL err=0x%x\n", (unsigned)err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    Serial.println("CAMERA_INIT: FAIL (no sensor)");
    return false;
  }

  s->set_framesize(s, FRAMESIZE_HD);
  s->set_quality(s, 12);
  s->set_vflip(s, 1);
  s->set_hmirror(s, 0);
  s->set_brightness(s, 1);
  s->set_contrast(s, 1);
  s->set_saturation(s, -1);
  s->set_sharpness(s, 1);
  s->set_denoise(s, 0);
  s->set_whitebal(s, 1);
  s->set_awb_gain(s, 1);
  s->set_wb_mode(s, 0);
  s->set_exposure_ctrl(s, 1);
  s->set_aec2(s, 0);
  s->set_ae_level(s, 0);
  s->set_gain_ctrl(s, 1);
  s->set_gainceiling(s, GAINCEILING_16X);
  s->set_bpc(s, 1);
  s->set_wpc(s, 1);
  s->set_raw_gma(s, 1);
  s->set_lenc(s, 1);

  Serial.printf("CAMERA_INIT: OK (OV3660 PID=0x%x, fb_count=2, free_psram=%u)\n",
                (unsigned)s->id.PID, (unsigned)ESP.getFreePsram());
  return true;
}

static bool connectWifiSta(uint32_t timeoutMs) {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long t0 = millis();
  bool led = false;
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < timeoutMs) {
    led = !led;
    digitalWrite(STATUS_LED_PIN, led ? HIGH : LOW);
    delay(200);
  }
  return (WiFi.status() == WL_CONNECTED);
}

void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  g_camMutex = xSemaphoreCreateMutex();

  Serial.setTxBufferSize(4096);
  Serial.begin(UART_BAUD);
  Serial.setDebugOutput(false);

#if SOC_USB_SERIAL_JTAG_SUPPORTED
  g_usbCdc.setTxBufferSize(8192);
  g_usbCdc.setTxTimeoutMs(250);
  g_usbCdc.begin();
#endif

  delay(600);
  Serial.println();
  Serial.println("=== FREENOVE ESP32-S3 OV3660 DUAL (WIFI + USB) ===");

  if (!initOv3660()) {
    return;
  }

  initSdCard();

  Serial.printf("WIFI_TRY: ssid=%s\n", WIFI_SSID);
  if (connectWifiSta(12000)) {
    g_apFallback = false;
    digitalWrite(STATUS_LED_PIN, HIGH);
    if (MDNS.begin("esp32s3-cam")) {
      Serial.println("MDNS: OK (esp32s3-cam.local)");
    } else {
      Serial.println("MDNS: FAIL");
    }
  } else {
    Serial.println("WIFI_STA: FAIL -> AP fallback");
    g_apFallback = true;
    WiFi.disconnect(true);
    delay(200);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_FALLBACK_SSID, AP_FALLBACK_PASS);
    digitalWrite(STATUS_LED_PIN, LOW);
  }

  if (!startServers()) {
    return;
  }

  printNetworkInfo(Serial);
  Serial.println("===SERVER_READY===");
  g_lastStatusMs = millis();
}

void loop() {
  if (!g_apFallback && WiFi.status() != WL_CONNECTED) {
    digitalWrite(STATUS_LED_PIN, LOW);
    if (!g_uartStream) Serial.println("WIFI_STA: reconnecting...");
    if (connectWifiSta(8000)) {
      digitalWrite(STATUS_LED_PIN, HIGH);
      if (!g_uartStream) printNetworkInfo(Serial);
    }
  }

  if (!g_uartStream && (millis() - g_lastStatusMs >= 30000)) {
    g_lastStatusMs = millis();
    printNetworkInfo(Serial);
  }

  delay(50);
}
