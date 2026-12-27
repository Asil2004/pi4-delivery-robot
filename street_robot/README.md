# Street Autonomous Robot — Smartfon + GPS + Chiqindi Aniqlash + Telegram Bot

Mavjud **`210 × 165 mm`** 2-qavatli fanera 4WD Mecanum korpus (`ESP32-S3` + `Arduino Uno` + `L293D`) da **hech qanday simni o‘zgartirmasdan** ko‘chada smartfon kamerasi, GPS, kompas va giroskop yordamida **`A → B`** avtonom yurish, chiqindilarni **oflayn** aniqlab aniq koordinata bilan **Telegram Bot** ga yuborish va **2 ta alohida tarmoqdagi** qurilmalardan boshqarish tizimi.

---

## Arxitektura

```text
[Robot Smartfoni (4G)]                         [Operator PC / 2-Tel (alohida Wi-Fi/4G)]
  Android Chrome PWA (/robot)                    Leaflet Xarita (/operator)
  - GPS + Kompas + Giroskop (Fusion)             - A -> B marshrut chizish
  - Kamera: 5-sektor + COCO-SSD + Blob           - START / PAUZA / STOP / D-Pad / AUX
  - IndexedDB oflayn rasm navbati                - Chiqindi pinlari & Jonli kamera
        │                │                                 │
        │ BLE 5.0        └──── HTTPS SSE + REST ───────────┘
        │ (~15 ms)                    │
        ▼                             ▼
[ESP32-S3 Dual-Bridge] ◄──── [Python Relay Server :8095 + Cloudflare HTTPS]
  (Wi-Fi HTTPS zaxira)           - SQLite DB + photos/ + GeoJSON eksport
        │                        - Telegram Bot sendPhoto + sendLocation
        │ GPIO 41 -> Uno A2 @ 38400 (H,0 + V,vx,vy,wz + STOP)
        ▼
[Arduino Uno + L293D + 4x TT Mecanum]
```

---

## Asosiy Fayllar

| Fayl | Vazifasi |
| --- | --- |
| `server.py` | FastAPI + SSE + SQLite + Telegram Relay server (qo‘shimcha `websockets`/`requests` siz!) |
| `store.py` | SQLite (`data/street_robot.db`) va `data/photos/` xotira, GeoJSON eksport |
| `telegram_client.py` | Sof stdlib Telegram Bot `sendPhoto` (multipart) + `sendLocation` + `sendMessage` |
| `static/robot.html` | Robot Android PWA (`/robot`): BLE ulanish, kamera/GPS/IMU, stol simulyatsiyasi |
| `static/operator.html` | Operator xarita paneli (`/operator`): `A→B` chizish, jonli kuzatuv, Telegram sozlamalari |
| `static/js/nav_engine.js` | WGS-84 Haversine/bearing, Gyro+Kompas+GPS fusion, Stanley CTE kontroller |
| `static/js/mission_fsm.js` | Holat mashinasi (`LITTER_PAUSE 1.2s`, `OBSTACLE_WAIT 4s`, `OBSTACLE_AVOID`, `SAFETY_STOP`) |
| `static/js/vision_engine.js` | 5-sektor yo‘l filtri + lazy `COCO-SSD` + yerdagi chiqindi blob detektori |
| `static/js/ble_bridge.js` | Web Bluetooth Nordic-UART GATT mijoz (`StreetRobot-ESP32`) |
| `static/js/offline_queue.js` | 4G uzilganda chiqindi rasmlarini `IndexedDB` da saqlab avtomatik yuklash |
| `static/js/sim_world.js` | Stolda `A→B` GPS, virtual chiqindi/odam va 4G uzilishini sinash simulyatori |
| `run_server.bat` / `run_tunnel.bat` | Server va Cloudflare HTTPS tunnelni ishga tushirish |
| `../arduino_firmware/esp32s3_street_bridge/` | ESP32-S3 Dual-Bridge firmvare (BLE asosiy + Wi-Fi HTTPS zaxira + 4x AUX PWM) |
| `../cad/generate_phone_mount_dxf.py` | Mavjud `210×165 mm` fanera `P2_TOP_DECK` ga tushadigan 3 mm smartfon tutqich DXF |

---

## Ishga Tushirish (Bosqichma-bosqich)

### 1. ESP32-S3 ga firmvare yuklash
1. `arduino_firmware/esp32s3_street_bridge/esp32s3_street_bridge.ino` faylini Arduino IDE da oching (`Freenove ESP32-S3 WROOM`).
2. `wifi_secrets.example.h` dan `wifi_secrets.h` nusxa oling (BLE asosiy rejimda Wi-Fi bo‘sh qolishi mumkin).
3. Yuklang — simlarni o‘zgartirish shart emas (`GPIO 41 -> Uno A2`, `GND <-> GND`).
4. Quvvat yongach IO48 LED **Qizil** yonadi (BLE kutmoqda).

### 2. Server va Cloudflare HTTPS Tunnelni ishga tushirish
1. `street_robot\run_server.bat` ni ishga tushiring (`http://127.0.0.1:8095`).
2. `cloudflared` o‘rnatilmagan bo‘lsa:
   ```powershell
   winget install Cloudflare.cloudflared
   ```
3. `street_robot\run_tunnel.bat` ni ishga tushiring — chiqqan `https://....trycloudflare.com` manzilini saqlab oling.

### 2b. Doimiy Server (Render.com + ixtiyoriy Supabase)
Kompyuterni o‘chirib qo‘yganda ham doimiy `https://....onrender.com` havolasi ishlashi uchun repozitoriy ildizida tayyor `render.yaml` Blueprint bor:
- **1-bosishda deploy:** `https://render.com/deploy?repo=https://github.com/Asil2004/pi4-delivery-robot`
- Muhit o‘zgaruvchilari (Render → Environment): `TG_BOT_TOKEN`, `TG_CHAT_ID`, `STREET_AUTH_TOKEN`, hamda ixtiyoriy `SUPABASE_URL`, `SUPABASE_KEY` (`supabase_schema.sql` ni Supabase SQL Editor da run qilib qo‘ying).

### 3. Telegram Bot ni ulash
1. Telegram da `@BotFather` orqali bot ochib **Bot Token** oling.
2. Botga bir marta `/start` yozing va **Chat ID** ingizni bilib oling (yoki guruhga qo‘shing).
3. `https://<tunnel>/operator` → **⚙ Sozlamalar & Telegram** → Token va Chat ID kiriting → **Saqlash** → **Telegram Test Xabar**.

### 4. Robot Smartfonini ulash (4G da)
1. Robot ustidagi **Android** telefonda Chrome dan `https://<tunnel>/robot` ni oching.
2. **ESP32 (BLE) ga ulanish** → `StreetRobot-ESP32` ni tanlang (LED **Ko‘k** bo‘ladi, Uno ga avtomatik `H,0` yuboriladi).
3. **Sensor + Kamera Yoqish** tugmasini bosing (kamera, GPS, kompas, giroskop va WakeLock faollashadi).

### 5. Stolda Simulyatsiya Testi (ko‘chaga chiqmasdan)
1. `/robot` da **Stol Simulyatsiyasi** → **SIM START (A→B)**.
2. `/operator` xaritada robot harakatini, virtual chiqindilar aniqlanganda `1.2 s` to‘xtab rasm olishini va Telegram ga **`sendPhoto` + `sendLocation`** kelishini tekshiring!
3. **GPS >12m Test** bosilganda darhol `SAFETY_STOP` ga o‘tishini, **4G Uzish Test** da esa robot yurishda davom etib rasmlarni `Navbat` (`IndexedDB`) da yig‘ishini tekshiring.

---

## Ko‘chada Sinashdan Oldin Tekshiruv Ro‘yxati
- [ ] `3 mm` fanera smartfon tutqich (`cad/phone_mount_3mm.dxf`) `P2_TOP_DECK` slotlariga mahkam o‘rnatilgan va kamera oynasi ochiq.
- [ ] Telefon ekrani yorqin va WakeLock faol.
- [ ] `/robot` da **GPS ±1.5–6 m**, **BLE: StreetRobot-ESP32**, **4G: ON**.
- [ ] **Yo‘lni Kalibrovka** tugmasi toza asfalt/trotuarga qaratilgan holda bosilgan.
- [ ] Operator `/operator` da **A → B** marshrut chizib **Marshrutni Yuborish** → **START (A→B)**.
- [ ] Dastlabki sinovda robot yonida yurib, **FAVQULODDA STOP** tugmasini tayyor tuting.

---

## Avtomatik Testlar

```powershell
python street_robot/test_street_robot.py
node street_robot/test_nav_logic.mjs
python cad/generate_phone_mount_dxf.py
```
