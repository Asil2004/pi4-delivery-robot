#include <Arduino.h>
#include "esp_camera.h"

struct CamPinout {
  const char *name;
  int pwdn;
  int reset;
  int xclk;
  int siod;
  int sioc;
  int y2;
  int y3;
  int y4;
  int y5;
  int y6;
  int y7;
  int y8;
  int y9;
  int vsync;
  int href;
  int pclk;
};

static const CamPinout kPinouts[] = {
  {"ESP32S3_EYE / Freenove ESP32-S3-WROOM", -1, -1, 15, 4, 5, 11, 9, 8, 10, 12, 18, 17, 16, 6, 7, 13},
  {"XIAO_ESP32S3", -1, -1, 10, 40, 39, 15, 17, 18, 16, 14, 12, 11, 48, 38, 47, 13},
  {"ESP32S3_CAM_LCD", -1, -1, 40, 17, 18, 13, 47, 14, 3, 12, 42, 41, 39, 21, 38, 11},
  {"M5STACK_CAMS3_UNIT", -1, 21, 11, 17, 41, 6, 15, 16, 7, 5, 10, 4, 13, 42, 18, 12},
  {"DFRobot_FireBeetle2_ESP32S3", -1, -1, 45, 1, 2, 39, 40, 41, 4, 7, 8, 46, 48, 6, 42, 5},
};

static const char kB64Table[] =
  "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static bool isValidJpeg(const uint8_t *buf, size_t len) {
  return (buf != nullptr && len > 100 &&
          buf[0] == 0xFF && buf[1] == 0xD8 &&
          buf[len - 2] == 0xFF && buf[len - 1] == 0xD9);
}

static const char *sensorNameFromPid(uint16_t pid) {
  switch (pid) {
    case 0x26:   return "OV2640";
    case 0x3660: return "OV3660";
    case 0x5640: return "OV5640";
    case 0x77:   return "OV7725";
    case 0x2145: return "GC2145";
    case 0x032a: return "GC032A";
    case 0x9b:   return "GC0308";
    default:     return "UNKNOWN";
  }
}

static void sendFrameBase64(const camera_fb_t *fb) {
  Serial.printf("===JPEG_BEGIN %u %u %u===\n",
                (unsigned)fb->len, (unsigned)fb->width, (unsigned)fb->height);

  char line[65];
  size_t linePos = 0;
  size_t linesSent = 0;
  const uint8_t *data = fb->buf;
  size_t len = fb->len;

  for (size_t i = 0; i < len; i += 3) {
    uint32_t b0 = data[i];
    uint32_t b1 = (i + 1 < len) ? data[i + 1] : 0;
    uint32_t b2 = (i + 2 < len) ? data[i + 2] : 0;
    uint32_t triple = (b0 << 16) | (b1 << 8) | b2;

    char c[4];
    c[0] = kB64Table[(triple >> 18) & 0x3F];
    c[1] = kB64Table[(triple >> 12) & 0x3F];
    c[2] = (i + 1 < len) ? kB64Table[(triple >> 6) & 0x3F] : '=';
    c[3] = (i + 2 < len) ? kB64Table[triple & 0x3F] : '=';

    for (int j = 0; j < 4; ++j) {
      line[linePos++] = c[j];
      if (linePos == 64) {
        line[64] = '\0';
        Serial.println(line);
        linePos = 0;
        linesSent++;
        if ((linesSent % 16) == 0) {
          Serial.flush();
          delay(1);
        }
      }
    }
  }

  if (linePos > 0) {
    line[linePos] = '\0';
    Serial.println(line);
  }
  Serial.flush();
  Serial.println("===JPEG_END===");
}

static bool cameraReady = false;

static void captureAndSendOne() {
  if (!cameraReady) {
    Serial.println("CAPTURE: FAIL (camera not initialized)");
    return;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("CAPTURE: FAIL (fb_get returned NULL)");
    return;
  }
  Serial.printf("CAPTURE_INFO: %ux%u, %u bytes, valid_jpeg=%s\n",
                (unsigned)fb->width, (unsigned)fb->height,
                (unsigned)fb->len, isValidJpeg(fb->buf, fb->len) ? "YES" : "NO");
  sendFrameBase64(fb);
  esp_camera_fb_return(fb);
}

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println("=== ESP32-S3 CAMERA TEST START ===");

  uint64_t mac = ESP.getEfuseMac();
  Serial.printf("CHIP_MODEL: %s rev%d\n", ESP.getChipModel(), ESP.getChipRevision());
  Serial.printf("CPU_FREQ_MHZ: %u\n", ESP.getCpuFreqMHz());
  Serial.printf("FLASH_SIZE_MB: %u\n", (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)));
  Serial.printf("PSRAM_FOUND: %s\n", psramFound() ? "YES" : "NO");
  Serial.printf("PSRAM_TOTAL_BYTES: %u\n", (unsigned)ESP.getPsramSize());
  Serial.printf("PSRAM_FREE_BYTES: %u\n", (unsigned)ESP.getFreePsram());
  Serial.printf("HEAP_FREE_BYTES: %u\n", (unsigned)ESP.getFreeHeap());
  Serial.printf("MAC: %02x:%02x:%02x:%02x:%02x:%02x\n",
                (uint8_t)(mac & 0xFF),
                (uint8_t)((mac >> 8) & 0xFF),
                (uint8_t)((mac >> 16) & 0xFF),
                (uint8_t)((mac >> 24) & 0xFF),
                (uint8_t)((mac >> 32) & 0xFF),
                (uint8_t)((mac >> 40) & 0xFF));

  const size_t numPinouts = sizeof(kPinouts) / sizeof(kPinouts[0]);
  int matchedIdx = -1;

  for (size_t i = 0; i < numPinouts; ++i) {
    const CamPinout &p = kPinouts[i];
    Serial.printf("TRY_PINOUT [%u/%u]: %s\n", (unsigned)(i + 1), (unsigned)numPinouts, p.name);

    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = p.y2;
    config.pin_d1 = p.y3;
    config.pin_d2 = p.y4;
    config.pin_d3 = p.y5;
    config.pin_d4 = p.y6;
    config.pin_d5 = p.y7;
    config.pin_d6 = p.y8;
    config.pin_d7 = p.y9;
    config.pin_xclk = p.xclk;
    config.pin_pclk = p.pclk;
    config.pin_vsync = p.vsync;
    config.pin_href = p.href;
    config.pin_sccb_sda = p.siod;
    config.pin_sccb_scl = p.sioc;
    config.pin_pwdn = p.pwdn;
    config.pin_reset = p.reset;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = psramFound() ? 2 : 1;
    config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    config.grab_mode = psramFound() ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
    config.sccb_i2c_port = 0;
    config.jpeg_buffer_size = 0;

    esp_err_t err = esp_camera_init(&config);
    if (err == ESP_OK) {
      matchedIdx = (int)i;
      break;
    }

    Serial.printf("PINOUT_FAIL: %s err=0x%x\n", p.name, (unsigned)err);
    esp_camera_deinit();
    delay(100);
  }

  if (matchedIdx < 0) {
    Serial.println("CAMERA_INIT: FAIL");
    Serial.println("===TEST_DONE===");
    return;
  }

  cameraReady = true;
  Serial.printf("CAMERA_INIT: OK (%s)\n", kPinouts[matchedIdx].name);

  sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr) {
    uint16_t pid = s->id.PID;
    Serial.printf("SENSOR_MODEL: %s\n", sensorNameFromPid(pid));
    Serial.printf("SENSOR_PID: 0x%x\n", (unsigned)pid);
    Serial.printf("SENSOR_VER: 0x%x\n", (unsigned)s->id.VER);
    Serial.printf("SENSOR_MIDH: 0x%x\n", (unsigned)s->id.MIDH);
    Serial.printf("SENSOR_MIDL: 0x%x\n", (unsigned)s->id.MIDL);

    if (matchedIdx == 0 && pid == 0x3660) {
      s->set_vflip(s, 1);
      Serial.println("SENSOR_ADJUST: vflip=1 applied for OV3660");
    }
  } else {
    Serial.println("SENSOR_INFO: esp_camera_sensor_get() returned NULL");
  }

  // Warmup frames so AE/AWB stabilizes
  for (int i = 0; i < 5; ++i) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) {
      esp_camera_fb_return(fb);
    }
    delay(100);
  }

  // Benchmark 5 consecutive VGA frames
  const int benchCount = 5;
  int validCount = 0;
  size_t minLen = SIZE_MAX;
  size_t maxLen = 0;
  size_t sumLen = 0;
  unsigned long t0 = millis();

  for (int i = 0; i < benchCount; ++i) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.printf("BENCH_FRAME %d: NULL\n", i + 1);
      continue;
    }
    bool ok = isValidJpeg(fb->buf, fb->len);
    if (ok) {
      validCount++;
    }
    if (fb->len < minLen) minLen = fb->len;
    if (fb->len > maxLen) maxLen = fb->len;
    sumLen += fb->len;
    esp_camera_fb_return(fb);
  }

  unsigned long elapsedMs = millis() - t0;
  float fps = (elapsedMs > 0) ? ((float)benchCount * 1000.0f / (float)elapsedMs) : 0.0f;
  size_t avgLen = (benchCount > 0) ? (sumLen / benchCount) : 0;
  if (minLen == SIZE_MAX) minLen = 0;

  Serial.printf("BENCH_RESULT: frames=%d valid=%d elapsed_ms=%lu fps=%.2f min_bytes=%u max_bytes=%u avg_bytes=%u\n",
                benchCount, validCount, elapsedMs, fps,
                (unsigned)minLen, (unsigned)maxLen, (unsigned)avgLen);

  // Capture and stream one final JPEG frame
  captureAndSendOne();
  Serial.println("===TEST_DONE===");
}

void loop() {
  if (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == 'c' || ch == 'C') {
      captureAndSendOne();
    }
  }
  delay(20);
}
