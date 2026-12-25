/*
 * Freenove ESP32-S3 WROOM + TY-OV3660-75MM-V2.0 (3MP OV3660)
 * Standalone Autonomous Obstacle-Avoidance Robot Brain
 *
 * Works BOTH:
 *   1) Hand-carry test (NO Arduino Uno / motors needed!):
 *      - Live annotated 320x240 "Robot Brain View" over Wi-Fi (:80 UI, :81/stream)
 *      - Onboard IO48 RGB LED shows decision (Green=FWD, Blue=LEFT, Yellow=RIGHT, Red=STOP/BLOCKED)
 *      - Serial @ 115200 prints live sector % and V,vx,vy,wz commands
 *   2) Full Robot mode (connect 2 wires to Arduino Uno + L293D):
 *      - ESP32-S3 GPIO 41 (TX1) -> Arduino Uno A2 (SoftwareSerial RX @ 38400)
 *      - ESP32-S3 GND           -> Arduino Uno GND
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_wifi.h"
#include "esp_camera.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "lwip/sockets.h"
#include "wifi_secrets.h"

// Exact Freenove ESP32-S3 WROOM OV3660 pinout
#define CAM_PIN_PWDN    -1
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK    15
#define CAM_PIN_SIOD     4
#define CAM_PIN_SIOC     5
#define CAM_PIN_D0      11  // Y2
#define CAM_PIN_D1       9  // Y3
#define CAM_PIN_D2       8  // Y4
#define CAM_PIN_D3      10  // Y5
#define CAM_PIN_D4      12  // Y6
#define CAM_PIN_D5      18  // Y7
#define CAM_PIN_D6      17  // Y8
#define CAM_PIN_D7      16  // Y9
#define CAM_PIN_VSYNC    6
#define CAM_PIN_HREF     7
#define CAM_PIN_PCLK    13

#define UNO_TX_PIN      41   // Free pin (no conflict with camera or microSD)
#define STATUS_LED_PIN   2
#define RGB_LED_PIN     48   // Onboard WS2812 RGB LED on Freenove ESP32-S3

#define IMG_W          320
#define IMG_H          240
#define NUM_SECTORS      5
#define MAX_STREAM_JPG_SIZE 65536

enum RobotMode : uint8_t {
  MODE_STOP   = 0,
  MODE_AUTO   = 1,
  MODE_MANUAL = 2,
};

struct VisionParams {
  float maxSpeed;     // m/s (0.08..0.40)
  int   colorThresh;  // sum(|dr|+|dg|+|db|) (40..220)
  int   edgeThresh;   // luma diff threshold (20..150)
  int   blockPct;     // free% below this = blocked (20..70)
  float kp;           // steering proportional gain (0.4..2.5)
  float kd;           // steering derivative gain (0.0..0.8)
};

static HardwareSerial    UnoSerial(1);
static httpd_handle_t    g_ctrlHttpd = nullptr;
static WiFiServer        g_streamServer(81);
static SemaphoreHandle_t g_jpgMutex  = nullptr;

static uint8_t *g_latestJpg    = nullptr;
static size_t   g_latestJpgLen = 0;
static volatile uint32_t g_jpgSeq = 0;
static volatile int  g_streamClientCount = 0;
static volatile bool g_reqJpgOnce = false;
static unsigned long g_lastJpgMs = 0;

static bool g_apFallback = false;
static volatile RobotMode g_mode = MODE_STOP;  // Safe boot: wait for user AUTO/MANUAL
static volatile bool g_reqCalibrate = false;
static bool g_floorCalibrated = false;
static uint32_t g_frameCount = 0;
static uint8_t g_floorDist[512];  // 8x8x8 RGB333 floor color distance map

static VisionParams g_params = { 0.24f, 105, 65, 45, 1.65f, 0.30f };

static volatile int   g_freePct[NUM_SECTORS] = { 100, 100, 100, 100, 100 };
static volatile float g_vx = 0.0f, g_vy = 0.0f, g_wz = 0.0f;
static volatile float g_manVx = 0.0f, g_manVy = 0.0f, g_manWz = 0.0f;
static volatile float g_visionFps = 0.0f;
static volatile float g_visionMs  = 0.0f;
static char g_action[24] = "INIT";

static float g_refR = 128.0f, g_refG = 128.0f, g_refB = 128.0f;
static float g_smoothVx = 0.0f, g_smoothWz = 0.0f;
static float g_prevErr  = 0.0f;
static int   g_latchDir = 0;
static unsigned long g_latchUntilMs = 0;
static unsigned long g_lastManCmdMs = 0;
static unsigned long g_lastUnoTxMs  = 0;
static unsigned long g_lastLogMs    = 0;

static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="uz">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>ESP32-S3 Avtonom Robot</title>
<style>
  :root { --bg:#0d1117; --card:#161b22; --line:#30363d; --txt:#e6edf3; --muted:#8b949e; }
  * { box-sizing:border-box; }
  body { margin:0; font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif; background:var(--bg); color:var(--txt); padding:12px; }
  .wrap { max-width:980px; margin:0 auto; display:grid; grid-template-columns:1fr 320px; gap:12px; }
  @media(max-width:780px){ .wrap{ grid-template-columns:1fr; } }
  .card { background:var(--card); border:1px solid var(--line); border-radius:12px; padding:12px; }
  h1 { margin:0 0 8px; font-size:17px; display:flex; justify-content:space-between; align-items:center; gap:8px; }
  .badge { font-size:12px; padding:3px 9px; border-radius:999px; background:#143622; color:#7ee787; border:1px solid #238636; }
  .video-box { background:#000; border-radius:10px; overflow:hidden; display:flex; justify-content:center; }
  .video-box img { width:100%; height:auto; max-height:380px; object-fit:contain; display:block; }
  .sectors { display:grid; grid-template-columns:repeat(5,1fr); gap:6px; margin-top:10px; }
  .sec { background:#0d1117; border:1px solid var(--line); border-radius:8px; padding:6px; text-align:center; font-size:12px; }
  .bar-bg { height:42px; background:#21262d; border-radius:5px; position:relative; overflow:hidden; margin-bottom:4px; }
  .bar-fill { position:absolute; bottom:0; left:0; right:0; background:#3fb950; transition:height 0.1s; }
  .stats { display:flex; flex-wrap:wrap; gap:10px; margin-top:10px; font-size:13px; color:var(--muted); }
  .stats b { color:var(--txt); }
  .modes { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; margin-bottom:10px; }
  button { background:#21262d; color:var(--txt); border:1px solid var(--line); border-radius:8px; padding:10px 8px; font-size:13px; font-weight:600; cursor:pointer; touch-action:manipulation; }
  button.auto.active { background:#238636; border-color:#2ea043; }
  button.man.active  { background:#1f6feb; border-color:#388bfd; }
  button.stop.active { background:#da3633; border-color:#f85149; }
  .dpad { display:grid; grid-template-columns:repeat(3,1fr); gap:6px; margin:10px 0; }
  .dpad button { padding:14px 6px; font-size:15px; }
  .row { margin-bottom:9px; }
  label { display:flex; justify-content:space-between; font-size:12px; color:var(--muted); margin-bottom:3px; }
  input[type=range] { width:100%; accent-color:#3fb950; }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h1><span>ESP32-S3 • OV3660 Avtonom Miya</span><span style="display:flex;gap:6px;align-items:center"><button type="button" onclick="reloadStream()" style="padding:3px 8px;font-size:12px">↻ Video</button><span class="badge" id="action">--</span></span></h1>
    <div class="video-box"><img id="stream" alt="Robot Brain View"></div>
    <div class="sectors">
      <div class="sec"><div class="bar-bg"><div class="bar-fill" id="b0"></div></div>L2: <b id="s0">--</b>%</div>
      <div class="sec"><div class="bar-bg"><div class="bar-fill" id="b1"></div></div>L1: <b id="s1">--</b>%</div>
      <div class="sec"><div class="bar-bg"><div class="bar-fill" id="b2"></div></div>C: <b id="s2">--</b>%</div>
      <div class="sec"><div class="bar-bg"><div class="bar-fill" id="b3"></div></div>R1: <b id="s3">--</b>%</div>
      <div class="sec"><div class="bar-bg"><div class="bar-fill" id="b4"></div></div>R2: <b id="s4">--</b>%</div>
    </div>
    <div class="stats">
      <span>Uno UART: <b id="cmd">STOP</b></span>
      <span>FPS: <b id="fps">--</b></span>
      <span>Vision: <b id="vms">--</b></span>
      <span>RSSI: <b id="rssi">--</b></span>
      <span>IP: <b id="ip">--</b></span>
    </div>
  </div>
  <div class="card">
    <div class="modes">
      <button class="auto" id="m_auto" onclick="setMode('auto')">AUTO</button>
      <button class="man"  id="m_manual" onclick="setMode('manual')">QO‘LDA</button>
      <button class="stop" id="m_stop" onclick="setMode('stop')">STOP</button>
    </div>
    <button style="width:100%;margin-bottom:8px;background:#1f3a52;border-color:#388bfd" onclick="calibrate()">Polni kalibrlash (bo‘sh joyga qarating)</button>
    <div class="dpad">
      <button onpointerdown="holdStart(0,ms(),0)" onpointerup="holdStop()" onpointerleave="holdStop()" onpointercancel="holdStop()">↙ Yonga</button>
      <button onpointerdown="holdStart(ms(),0,0)" onpointerup="holdStop()" onpointerleave="holdStop()" onpointercancel="holdStop()">▲ Old</button>
      <button onpointerdown="holdStart(0,-ms(),0)" onpointerup="holdStop()" onpointerleave="holdStop()" onpointercancel="holdStop()">↘ Yonga</button>
      <button onpointerdown="holdStart(0,0,1.45)" onpointerup="holdStop()" onpointerleave="holdStop()" onpointercancel="holdStop()">↺ Chap</button>
      <button onclick="holdStop();mv(0,0,0)" style="background:#da3633">■ STOP</button>
      <button onpointerdown="holdStart(0,0,-1.45)" onpointerup="holdStop()" onpointerleave="holdStop()" onpointercancel="holdStop()">↻ O‘ng</button>
      <div></div>
      <button onpointerdown="holdStart(-ms(),0,0)" onpointerup="holdStop()" onpointerleave="holdStop()" onpointercancel="holdStop()">▼ Orqa</button>
      <div></div>
    </div>
    <div class="row"><label><span>Maks tezlik (m/s)</span><b id="v_max_speed">0.24</b></label><input type="range" id="max_speed" min="0.10" max="0.40" step="0.02" value="0.24"></div>
    <div class="row"><label><span>Rang sezgirlik</span><b id="v_color_thresh">105</b></label><input type="range" id="color_thresh" min="40" max="220" step="5" value="105"></div>
    <div class="row"><label><span>Kontur (edge) sezgirlik</span><b id="v_edge_thresh">65</b></label><input type="range" id="edge_thresh" min="20" max="150" step="5" value="65"></div>
    <div class="row"><label><span>To‘siq chegarasi (%)</span><b id="v_block_pct">45</b></label><input type="range" id="block_pct" min="20" max="70" step="2" value="45"></div>
    <div class="row"><label><span>Burilish kuchi (Kp)</span><b id="v_kp">1.65</b></label><input type="range" id="kp" min="0.5" max="3.0" step="0.05" value="1.65"></div>
  </div>
</div>
<script>
const streamImg = document.getElementById('stream');
let retryTimer = null;
function reloadStream(){
  if (retryTimer) { clearTimeout(retryTimer); retryTimer = null; }
  streamImg.src = `http://${location.hostname}:81/stream?t=${Date.now()}`;
}
streamImg.onerror = () => {
  if (!retryTimer) retryTimer = setTimeout(reloadStream, 1500);
};
reloadStream();

let holdTimer = null;
let cmdBusy = false;
function ms(){ return parseFloat(document.getElementById('max_speed').value) || 0.24; }
function setMode(m){ holdStop(); fetch('/cmd?mode=' + m).catch(()=>{}); }
function calibrate(){ fetch('/calibrate').catch(()=>{}); }
function mv(vx,vy,wz,force){
  if (!force && cmdBusy) return;
  cmdBusy = true;
  const ac = new AbortController();
  const to = setTimeout(()=>ac.abort(), 1500);
  fetch(`/cmd?mode=manual&vx=${vx}&vy=${vy}&wz=${wz}`, {signal: ac.signal})
    .catch(()=>{}).finally(()=>{ clearTimeout(to); cmdBusy = false; });
}
function holdStart(vx,vy,wz){
  holdStop();
  mv(vx,vy,wz,true);
  holdTimer = setInterval(()=>mv(vx,vy,wz,false), 220);
}
function holdStop(){
  if (holdTimer) { clearInterval(holdTimer); holdTimer = null; mv(0,0,0,true); }
}
['max_speed','color_thresh','edge_thresh','block_pct','kp'].forEach(k=>{
  const el = document.getElementById(k);
  const out = document.getElementById('v_' + k);
  el.oninput = () => out.textContent = el.value;
  el.onchange = () => fetch(`/config?var=${k}&val=${el.value}`).catch(()=>{});
});
async function poll(){
  const ac = new AbortController();
  const to = setTimeout(()=>ac.abort(), 2500);
  try {
    const s = await (await fetch('/status', {signal: ac.signal})).json();
    document.getElementById('action').textContent = s.action;
    document.getElementById('cmd').textContent = `V,${s.vx.toFixed(2)},${s.vy.toFixed(2)},${s.wz.toFixed(2)}`;
    document.getElementById('fps').textContent = s.fps.toFixed(1);
    document.getElementById('vms').textContent = s.vision_ms.toFixed(1) + ' ms';
    document.getElementById('rssi').textContent = s.rssi + ' dBm';
    document.getElementById('ip').textContent = s.ip;
    ['auto','manual','stop'].forEach(m=>{
      document.getElementById('m_' + m).classList.toggle('active', s.mode === m);
    });
    for (let i=0;i<5;i++){
      const p = s.free[i];
      document.getElementById('s'+i).textContent = p;
      const b = document.getElementById('b'+i);
      b.style.height = p + '%';
      b.style.background = p >= 62 ? '#3fb950' : (p >= s.block_pct ? '#d29922' : '#f85149');
    }
  } catch(e){} finally {
    clearTimeout(to);
    setTimeout(poll, 550);
  }
}
poll();
</script>
</body>
</html>)rawliteral";

static inline uint16_t packRgb565BE(uint8_t r, uint8_t g, uint8_t b) {
  uint16_t p = ((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
  return (uint16_t)((p >> 8) | (p << 8));
}

static inline void setPx(uint16_t *buf, int x, int y, uint16_t c) {
  if (x >= 0 && x < IMG_W && y >= 0 && y < IMG_H) {
    buf[y * IMG_W + x] = c;
  }
}

static inline void decodeRgb565BE(uint16_t raw, int &r, int &g, int &b) {
  uint16_t p = (uint16_t)((raw >> 8) | (raw << 8));
  r = ((p >> 11) & 0x1F) << 3;
  g = ((p >> 5) & 0x3F) << 2;
  b = (p & 0x1F) << 3;
}

static void updateRgbLed(uint8_t r, uint8_t g, uint8_t b) {
  static uint8_t lr = 255, lg = 255, lb = 255;
  if (r == lr && g == lg && b == lb) return;
  lr = r; lg = g; lb = b;
  rgbLedWrite(RGB_LED_PIN, r, g, b);
}

static inline uint16_t rgb333Idx(int r, int g, int b) {
  return (uint16_t)(((r >> 5) << 6) | ((g >> 5) << 3) | (b >> 5));
}

static void calibrateFloorFromFrame(const uint16_t *pix) {
  memset(g_floorDist, 255, sizeof(g_floorDist));
  // Learn multi-color floor palette (works on patterned carpets!)
  for (int y = 176; y < 232; y += 2) {
    for (int x = 56; x < 264; x += 2) {
      int r, g, b;
      decodeRgb565BE(pix[y * IMG_W + x], r, g, b);
      g_floorDist[rgb333Idx(r, g, b)] = 0;
    }
  }
  // 3-step Manhattan dilation in RGB333 cube (fills distances 1, 2, 3)
  for (int step = 0; step < 3; ++step) {
    uint8_t nextVal = (uint8_t)(step + 1);
    for (int r = 0; r < 8; ++r) {
      for (int g = 0; g < 8; ++g) {
        for (int b = 0; b < 8; ++b) {
          int idx = (r << 6) | (g << 3) | b;
          if (g_floorDist[idx] != step) continue;
          if (r > 0 && g_floorDist[((r - 1) << 6) | (g << 3) | b] == 255) g_floorDist[((r - 1) << 6) | (g << 3) | b] = nextVal;
          if (r < 7 && g_floorDist[((r + 1) << 6) | (g << 3) | b] == 255) g_floorDist[((r + 1) << 6) | (g << 3) | b] = nextVal;
          if (g > 0 && g_floorDist[(r << 6) | ((g - 1) << 3) | b] == 255) g_floorDist[(r << 6) | ((g - 1) << 3) | b] = nextVal;
          if (g < 7 && g_floorDist[(r << 6) | ((g + 1) << 3) | b] == 255) g_floorDist[(r << 6) | ((g + 1) << 3) | b] = nextVal;
          if (b > 0 && g_floorDist[(r << 6) | (g << 3) | (b - 1)] == 255) g_floorDist[(r << 6) | (g << 3) | (b - 1)] = nextVal;
          if (b < 7 && g_floorDist[(r << 6) | (g << 3) | (b + 1)] == 255) g_floorDist[(r << 6) | (g << 3) | (b + 1)] = nextVal;
        }
      }
    }
  }
  g_floorCalibrated = true;
}

static void processVisionFrame(camera_fb_t *fb) {
  if (!fb || !fb->buf || fb->len < (size_t)(IMG_W * IMG_H * 2)) return;
  int64_t t0 = esp_timer_get_time();
  uint16_t *pix = (uint16_t *)fb->buf;
  g_frameCount++;

  // 1. Auto-calibrate once OV3660 AWB/AEC settles (~2.7s), or on user button press
  if (g_reqCalibrate || (!g_floorCalibrated && g_frameCount >= 30)) {
    calibrateFloorFromFrame(pix);
    g_reqCalibrate = false;
  }

  // 2. Bottom-up raycast across 5 sectors (8 rays per sector = 40 rays)
  const int secW = IMG_W / NUM_SECTORS;  // 64 px
  const int cThresh = g_params.colorThresh;
  const int eThresh = g_params.edgeThresh;
  const uint8_t maxBinDist = (cThresh < 75) ? 0 : (cThresh <= 130 ? 1 : (cThresh <= 185 ? 2 : 3));
  const int yBot = 228;
  const int yTop = 108;
  const int spanY = yBot - yTop;  // 120 px

  const uint16_t cGreen  = packRgb565BE(40, 220, 80);
  const uint16_t cYellow = packRgb565BE(240, 190, 40);
  const uint16_t cRed    = packRgb565BE(245, 65, 60);
  const uint16_t cCyan   = packRgb565BE(40, 210, 255);
  const uint16_t cWhite  = packRgb565BE(255, 255, 255);

  int freePct[NUM_SECTORS];
  int rayHitY[NUM_SECTORS][8];

  for (int s = 0; s < NUM_SECTORS; ++s) {
    int x0 = s * secW;
    long sumFree = 0;

    for (int ri = 0; ri < 8; ++ri) {
      int x = x0 + 4 + ri * 8;
      int prevLuma = -1;
      int badStreak = 0;
      int hitY = yTop;

      if (g_floorCalibrated) {
        for (int y = yBot; y >= yTop; y -= 4) {
          int r, g, b;
          decodeRgb565BE(pix[y * IMG_W + x], r, g, b);
          int luma = (r * 3 + g * 6 + b) / 10;
          bool colorBad = (g_floorDist[rgb333Idx(r, g, b)] > maxBinDist);
          bool edgeBad  = (eThresh < 145 && prevLuma >= 0 && abs(luma - prevLuma) > eThresh);
          prevLuma = luma;

          if (colorBad || edgeBad) {
            badStreak++;
            if (badStreak >= 3) {
              hitY = min(yBot, y + 12);
              break;
            }
          } else {
            badStreak = 0;
          }
        }
      }
      rayHitY[s][ri] = hitY;
      int pct = ((yBot - hitY) * 100) / spanY;
      sumFree += constrain(pct, 0, 100);
    }

    freePct[s] = constrain((int)(sumFree / 8), 0, 100);
    g_freePct[s] = freePct[s];
  }

  // 3. Smooth PD obstacle-avoidance steering (stronger turns for TT + L293D)
  const float maxSpd = g_params.maxSpeed;
  const int blk = g_params.blockPct;
  const float kp = g_params.kp;
  const float kd = g_params.kd;

  float targetVx = 0.0f, targetVy = 0.0f, targetWz = 0.0f;
  const char *act = "STOP";
  uint8_t ledR = 10, ledG = 10, ledB = 10;

  if (g_mode == MODE_STOP) {
    g_smoothVx = 0.0f;
    g_smoothWz = 0.0f;
    g_prevErr = 0.0f;
    act = "STOP";
    ledR = 8; ledG = 8; ledB = 8;
  } else if (g_mode == MODE_MANUAL) {
    if ((millis() - g_lastManCmdMs) > 600) {
      g_manVx = 0.0f; g_manVy = 0.0f; g_manWz = 0.0f;
    }
    targetVx = g_manVx;
    targetVy = g_manVy;
    targetWz = g_manWz;
    g_smoothVx = targetVx;
    g_smoothWz = targetWz;
    act = "QO'LDA";
    ledR = 30; ledG = 0; ledB = 45;
  } else {
    float leftScore   = (freePct[0] * 0.6f + freePct[1] * 0.4f) / 100.0f;
    float rightScore  = (freePct[4] * 0.6f + freePct[3] * 0.4f) / 100.0f;
    float centerScore = freePct[2] / 100.0f;

    float err = leftScore - rightScore;
    float dErr = err - g_prevErr;
    g_prevErr = err;

    unsigned long now = millis();
    if (freePct[2] < blk && freePct[1] < blk && freePct[3] < blk) {
      if (now >= g_latchUntilMs || g_latchDir == 0) {
        g_latchDir = (leftScore >= rightScore) ? 1 : -1;
        g_latchUntilMs = now + 550;
      }
      targetVx = 0.0f;
      targetWz = g_latchDir * 1.45f;
      act = (g_latchDir > 0) ? "BLOK: CHAP" : "BLOK: O'NG";
      ledR = 55; ledG = 0; ledB = 0;
    } else if (freePct[2] < blk) {
      int dir = (leftScore >= rightScore) ? 1 : -1;
      targetVx = maxSpd * 0.25f;
      targetWz = dir * 1.25f;
      act = (dir > 0) ? "AYLAN: CHAP" : "AYLAN: O'NG";
      ledR = (dir > 0) ? 0 : 45;
      ledG = (dir > 0) ? 10 : 30;
      ledB = (dir > 0) ? 50 : 0;
    } else {
      g_latchDir = 0;
      float rawWz = kp * err + kd * dErr;
      targetWz = constrain(rawWz, -1.55f, 1.55f);
      float slowFactor = constrain(centerScore, 0.45f, 1.0f);
      targetVx = maxSpd * slowFactor * (1.0f - 0.35f * fabs(targetWz) / 1.55f);

      if (targetWz > 0.25f) {
        act = "CHAPGA";
        ledR = 0; ledG = 12; ledB = 45;
      } else if (targetWz < -0.25f) {
        act = "O'NGGA";
        ledR = 40; ledG = 28; ledB = 0;
      } else {
        act = "OLDINGA";
        ledR = 0; ledG = 45; ledB = 0;
      }
    }

    g_smoothVx = g_smoothVx * 0.40f + targetVx * 0.60f;
    g_smoothWz = g_smoothWz * 0.40f + targetWz * 0.60f;
  }

  g_vx = g_smoothVx;
  g_vy = targetVy;
  g_wz = g_smoothWz;
  strncpy(g_action, act, sizeof(g_action) - 1);
  g_action[sizeof(g_action) - 1] = '\0';
  updateRgbLed(ledR, ledG, ledB);

  // 4. Draw live HUD & encode JPEG ONLY when someone watches (~8.5 FPS, quality 58)
  unsigned long nowMs = millis();
  bool doJpg = g_reqJpgOnce || (g_streamClientCount > 0 && (nowMs - g_lastJpgMs) >= 115);
  if (doJpg) {
    g_reqJpgOnce = false;
    g_lastJpgMs = nowMs;

    for (int s = 0; s < NUM_SECTORS; ++s) {
      int x0 = s * secW;
      for (int ri = 0; ri < 8; ++ri) {
        int rx = x0 + 4 + ri * 8;
        int hy = rayHitY[s][ri];
        uint16_t dotCol = (hy <= 116) ? cGreen : (hy <= 176 ? cYellow : cRed);
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) setPx(pix, rx + dx, hy + dy, dotCol);
        }
      }
    }

    // Horizon line (2 px thick)
    for (int x = 0; x < IMG_W; ++x) { setPx(pix, x, 108, cCyan); setPx(pix, x, 109, cCyan); }
    // Floor calibration box outline (matches wide sample patch x=56..264, y=176..232)
    for (int x = 56; x < 264; ++x) {
      setPx(pix, x, 176, cCyan); setPx(pix, x, 177, cCyan);
      setPx(pix, x, 230, cCyan); setPx(pix, x, 231, cCyan);
    }
    for (int y = 176; y < 232; ++y) {
      setPx(pix, 56, y, cCyan); setPx(pix, 57, y, cCyan);
      setPx(pix, 262, y, cCyan); setPx(pix, 263, y, cCyan);
    }

    // 5 sector indicator bars (bottom edge)
    for (int s = 0; s < NUM_SECTORS; ++s) {
      uint16_t col = (freePct[s] >= 62) ? cGreen : (freePct[s] >= blk ? cYellow : cRed);
      int x0 = s * secW;
      int barH = (freePct[s] * 20) / 100;
      for (int y = IMG_H - 1; y >= IMG_H - 1 - barH; --y) {
        for (int x = x0 + 4; x < x0 + secW - 4; ++x) {
          setPx(pix, x, y, col);
        }
      }
      if (s > 0) {
        for (int y = 108; y < IMG_H; y += 4) {
          setPx(pix, x0, y, cWhite);
          setPx(pix, x0, y + 1, cWhite);
        }
      }
    }

    // Steering marker at top
    int steerX = (IMG_W / 2) - (int)(g_smoothWz * 90.0f);
    steerX = constrain(steerX, 10, IMG_W - 11);
    for (int y = 6; y < 20; ++y) {
      for (int x = steerX - 6; x <= steerX + 6; ++x) {
        setPx(pix, x, y, cGreen);
      }
    }

    // 5. Encode annotated frame to JPEG (quality 58 = ~3x lighter Wi-Fi traffic)
    uint8_t *jpgBuf = nullptr;
    size_t jpgLen = 0;
    if (fmt2jpg(fb->buf, fb->len, IMG_W, IMG_H, PIXFORMAT_RGB565, 58, &jpgBuf, &jpgLen)) {
      if (g_jpgMutex && xSemaphoreTake(g_jpgMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        uint8_t *tmp = (uint8_t *)realloc(g_latestJpg, jpgLen);
        if (tmp) {
          g_latestJpg = tmp;
          memcpy(g_latestJpg, jpgBuf, jpgLen);
          g_latestJpgLen = jpgLen;
          g_jpgSeq++;
        }
        xSemaphoreGive(g_jpgMutex);
      }
      free(jpgBuf);
    }
  }

  float vms = (float)(esp_timer_get_time() - t0) / 1000.0f;
  g_visionMs = (g_visionMs <= 0.1f) ? vms : (g_visionMs * 0.7f + vms * 0.3f);
}

static void visionTask(void *pv) {
  (void)pv;
  int64_t prevUs = 0;

  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    processVisionFrame(fb);
    esp_camera_fb_return(fb);

    int64_t nowUs = esp_timer_get_time();
    if (prevUs > 0) {
      int64_t dtUs = nowUs - prevUs;
      if (dtUs > 1000) {
        float inst = 1000000.0f / (float)dtUs;
        g_visionFps = (g_visionFps <= 0.1f) ? inst : (g_visionFps * 0.75f + inst * 0.25f);
      }
    }
    prevUs = nowUs;

    unsigned long nowMs = millis();
    if (nowMs - g_lastUnoTxMs >= 50) {  // 20 Hz output to Arduino Uno
      g_lastUnoTxMs = nowMs;
      if (g_mode == MODE_STOP) {
        UnoSerial.print("STOP\n");
      } else {
        UnoSerial.printf("V,%.3f,%.3f,%.3f\n", (double)g_vx, (double)g_vy, (double)g_wz);
      }
    }

    if (nowMs - g_lastLogMs >= 300) {
      g_lastLogMs = nowMs;
      Serial.printf("AUTO [%s] S=[%d,%d,%d,%d,%d] V,%.2f,%.2f,%.2f | %.1f FPS (%.1f ms)\n",
                    g_action,
                    (int)g_freePct[0], (int)g_freePct[1], (int)g_freePct[2],
                    (int)g_freePct[3], (int)g_freePct[4],
                    (double)g_vx, (double)g_vy, (double)g_wz,
                    (double)g_visionFps, (double)g_visionMs);
    }

    vTaskDelay(pdMS_TO_TICKS(15));
  }
}

static bool writeAllFd(int fd, const uint8_t *buf, size_t len) {
  if (fd < 0) return false;
  size_t sent = 0;
  unsigned long lastMs = millis();
  while (sent < len) {
    size_t chunk = (len - sent > 2872) ? 2872 : (len - sent);
    ssize_t n = send(fd, buf + sent, chunk, 0);
    if (n > 0) {
      sent += (size_t)n;
      lastMs = millis();
    } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      if ((millis() - lastMs) > 1500) return false;
      vTaskDelay(pdMS_TO_TICKS(1));
    } else {
      return false;
    }
  }
  return true;
}

static void streamTask(void *pv) {
  (void)pv;
  static const int MAX_CLIENTS = 2;
  static const char HTTP_HDR[] =
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
      "Access-Control-Allow-Origin: *\r\n"
      "Cache-Control: no-store\r\n"
      "Connection: close\r\n\r\n";

  WiFiClient clients[MAX_CLIENTS];
  uint8_t *localBuf = (uint8_t *)ps_malloc(MAX_STREAM_JPG_SIZE);
  if (!localBuf) localBuf = (uint8_t *)malloc(MAX_STREAM_JPG_SIZE);
  char partHdr[128];
  uint32_t lastSentSeq = 0;

  while (true) {
    if (g_streamServer.hasClient()) {
      WiFiClient next = g_streamServer.accept();
      if (next) {
        next.setNoDelay(true);
        int fd = next.fd();
        if (fd >= 0) {
          struct timeval tv = { 1, 500000 };
          setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        }
        unsigned long t0 = millis();
        while ((millis() - t0) < 400 && next.available()) next.read();
        if (!writeAllFd(fd, (const uint8_t *)HTTP_HDR, strlen(HTTP_HDR))) {
          next.stop();
        } else {
          int slot = 0;
          for (int i = 0; i < MAX_CLIENTS; ++i) {
            if (!clients[i] || !clients[i].connected()) { slot = i; break; }
          }
          if (clients[slot]) clients[slot].stop();
          clients[slot] = next;
        }
      }
    }

    int active = 0;
    for (int i = 0; i < MAX_CLIENTS; ++i) {
      if (clients[i] && clients[i].connected() && clients[i].fd() >= 0) active++;
      else if (clients[i]) clients[i].stop();
    }
    g_streamClientCount = active;
    if (active == 0 || !localBuf) {
      vTaskDelay(pdMS_TO_TICKS(25));
      continue;
    }

    size_t len = 0;
    if (g_jpgMutex && xSemaphoreTake(g_jpgMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (g_jpgSeq != lastSentSeq && g_latestJpg && g_latestJpgLen > 0 && g_latestJpgLen <= MAX_STREAM_JPG_SIZE) {
        memcpy(localBuf, g_latestJpg, g_latestJpgLen);
        len = g_latestJpgLen;
        lastSentSeq = g_jpgSeq;
      }
      xSemaphoreGive(g_jpgMutex);
    }

    if (len > 0) {
      int hlen = snprintf(partHdr, sizeof(partHdr),
                          "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                          (unsigned)len);
      for (int i = 0; i < MAX_CLIENTS; ++i) {
        if (!clients[i] || !clients[i].connected()) continue;
        int fd = clients[i].fd();
        bool ok = writeAllFd(fd, (const uint8_t *)partHdr, (size_t)hlen) &&
                  writeAllFd(fd, localBuf, len);
        if (!ok) clients[i].stop();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(len > 0 ? 15 : 10));
  }
}

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, strlen(INDEX_HTML));
}

static esp_err_t captureHandler(httpd_req_t *req) {
  if (!g_latestJpg || g_latestJpgLen == 0 || (millis() - g_lastJpgMs) > 300) {
    uint32_t oldSeq = g_jpgSeq;
    g_reqJpgOnce = true;
    unsigned long t0 = millis();
    while (g_jpgSeq == oldSeq && (millis() - t0) < 250) {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
  esp_err_t res = ESP_FAIL;
  if (g_jpgMutex && xSemaphoreTake(g_jpgMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (g_latestJpg && g_latestJpgLen > 0) {
      httpd_resp_set_type(req, "image/jpeg");
      httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
      httpd_resp_set_hdr(req, "Cache-Control", "no-store");
      httpd_resp_set_hdr(req, "Connection", "close");
      res = httpd_resp_send(req, (const char *)g_latestJpg, g_latestJpgLen);
    }
    xSemaphoreGive(g_jpgMutex);
  }
  if (res != ESP_OK) httpd_resp_send_500(req);
  return res;
}

static esp_err_t statusHandler(httpd_req_t *req) {
  String ip = g_apFallback ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  const char *modeStr = (g_mode == MODE_AUTO) ? "auto" : (g_mode == MODE_MANUAL ? "manual" : "stop");
  char json[420];
  int n = snprintf(
      json, sizeof(json),
      "{\"mode\":\"%s\",\"action\":\"%s\",\"vx\":%.3f,\"vy\":%.3f,\"wz\":%.3f,"
      "\"free\":[%d,%d,%d,%d,%d],\"block_pct\":%d,\"fps\":%.1f,\"vision_ms\":%.1f,"
      "\"rssi\":%d,\"ip\":\"%s\"}",
      modeStr, g_action, (double)g_vx, (double)g_vy, (double)g_wz,
      (int)g_freePct[0], (int)g_freePct[1], (int)g_freePct[2],
      (int)g_freePct[3], (int)g_freePct[4],
      g_params.blockPct, (double)g_visionFps, (double)g_visionMs,
      g_apFallback ? 0 : WiFi.RSSI(), ip.c_str());
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Connection", "close");
  return httpd_resp_send(req, json, n);
}

static esp_err_t cmdHandler(httpd_req_t *req) {
  char query[128] = {}, val[24] = {};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    if (httpd_query_key_value(query, "mode", val, sizeof(val)) == ESP_OK) {
      if (!strcmp(val, "auto"))        g_mode = MODE_AUTO;
      else if (!strcmp(val, "manual")) g_mode = MODE_MANUAL;
      else if (!strcmp(val, "stop"))   g_mode = MODE_STOP;
    }
    if (httpd_query_key_value(query, "vx", val, sizeof(val)) == ESP_OK) {
      g_manVx = constrain(atof(val), -0.45f, 0.45f);
      g_lastManCmdMs = millis();
    }
    if (httpd_query_key_value(query, "vy", val, sizeof(val)) == ESP_OK) {
      g_manVy = constrain(atof(val), -0.45f, 0.45f);
      g_lastManCmdMs = millis();
    }
    if (httpd_query_key_value(query, "wz", val, sizeof(val)) == ESP_OK) {
      g_manWz = constrain(atof(val), -2.0f, 2.0f);
      g_lastManCmdMs = millis();
    }
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Connection", "close");
  return httpd_resp_send(req, "OK", 2);
}

static esp_err_t calibrateHandler(httpd_req_t *req) {
  g_reqCalibrate = true;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Connection", "close");
  return httpd_resp_send(req, "OK", 2);
}

static esp_err_t configHandler(httpd_req_t *req) {
  char query[128] = {}, var[24] = {}, valStr[24] = {};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
      httpd_query_key_value(query, "var", var, sizeof(var)) == ESP_OK &&
      httpd_query_key_value(query, "val", valStr, sizeof(valStr)) == ESP_OK) {
    float fv = atof(valStr);
    if (!strcmp(var, "max_speed"))         g_params.maxSpeed    = constrain(fv, 0.10f, 0.40f);
    else if (!strcmp(var, "color_thresh")) g_params.colorThresh = constrain((int)fv, 40, 220);
    else if (!strcmp(var, "edge_thresh"))  g_params.edgeThresh  = constrain((int)fv, 20, 150);
    else if (!strcmp(var, "block_pct"))    g_params.blockPct    = constrain((int)fv, 20, 70);
    else if (!strcmp(var, "kp"))           g_params.kp          = constrain(fv, 0.5f, 3.0f);
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Connection", "close");
  return httpd_resp_send(req, "OK", 2);
}

static bool initCamera() {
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
  config.pixel_format     = PIXFORMAT_RGB565;
  config.frame_size       = FRAMESIZE_QVGA;  // 320x240 crisp vision
  config.fb_count         = 2;
  config.fb_location      = CAMERA_FB_IN_PSRAM;
  config.grab_mode        = CAMERA_GRAB_LATEST;
  config.sccb_i2c_port    = 0;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("CAMERA_INIT: FAIL err=0x%x\n", (unsigned)err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 1);
    s->set_hmirror(s, 0);
    s->set_brightness(s, 1);
    s->set_contrast(s, 1);
    s->set_saturation(s, -1);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 0);
    s->set_gain_ctrl(s, 1);
    s->set_gainceiling(s, GAINCEILING_16X);
    s->set_bpc(s, 1);
    s->set_wpc(s, 1);
    s->set_raw_gma(s, 1);
    s->set_lenc(s, 1);
  }
  Serial.println("CAMERA_INIT: OK (OV3660 320x240 RGB565)");
  return true;
}

static bool startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.stack_size = 8192;
  cfg.max_uri_handlers = 12;
  cfg.max_open_sockets = 7;
  cfg.recv_wait_timeout = 3;
  cfg.send_wait_timeout = 3;
  cfg.lru_purge_enable = true;

  httpd_uri_t uris[] = {
    { "/",          HTTP_GET, indexHandler,     nullptr },
    { "/capture",   HTTP_GET, captureHandler,   nullptr },
    { "/status",    HTTP_GET, statusHandler,    nullptr },
    { "/cmd",       HTTP_GET, cmdHandler,       nullptr },
    { "/calibrate", HTTP_GET, calibrateHandler, nullptr },
    { "/config",    HTTP_GET, configHandler,    nullptr },
  };
  if (httpd_start(&g_ctrlHttpd, &cfg) != ESP_OK) return false;
  for (auto &u : uris) httpd_register_uri_handler(g_ctrlHttpd, &u);

  g_streamServer.begin();
  xTaskCreatePinnedToCore(visionTask, "robot_vision", 8192, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(streamTask, "robot_stream", 6144, nullptr, 1, nullptr, 0);
  return true;
}

void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);
  updateRgbLed(0, 0, 40);

  g_jpgMutex = xSemaphoreCreateMutex();
  Serial.begin(115200);
  UnoSerial.begin(38400, SERIAL_8N1, -1, UNO_TX_PIN);
  delay(600);

  Serial.println();
  Serial.println("=== ESP32-S3 OV3660 AUTONOMOUS ROBOT BRAIN ===");

  if (!initCamera()) {
    updateRgbLed(60, 0, 0);
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 10000) {
    digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
    delay(200);
  }

  if (WiFi.status() == WL_CONNECTED) {
    g_apFallback = false;
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    WiFi.setTxPower(WIFI_POWER_15dBm);
    digitalWrite(STATUS_LED_PIN, HIGH);
    MDNS.begin("esp32s3-robot");
    Serial.printf("WIFI_IP: %s (http://esp32s3-robot.local)\n", WiFi.localIP().toString().c_str());
  } else {
    g_apFallback = true;
    WiFi.disconnect(true);
    delay(150);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_FALLBACK_SSID, AP_FALLBACK_PASS);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    WiFi.setTxPower(WIFI_POWER_15dBm);
    Serial.printf("AP_MODE: %s IP=%s\n", AP_FALLBACK_SSID, WiFi.softAPIP().toString().c_str());
  }

  startServers();
  Serial.println("UNO_UART_TX: GPIO 41 @ 38400 -> Uno A2 (RX)");
  Serial.println("===ROBOT_READY===");
}

void loop() {
  if (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'c' || c == 'C') g_reqCalibrate = true;
    else if (c == 'a' || c == 'A') g_mode = MODE_AUTO;
    else if (c == 's' || c == 'S') g_mode = MODE_STOP;
  }
  delay(100);
}
