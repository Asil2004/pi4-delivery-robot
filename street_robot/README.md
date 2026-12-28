# Street Autonomous Robot — Smartfon + GPS + Chiqindi Aniqlash + Telegram Bot

Mavjud **`210 × 165 mm`** 2-qavatli fanera 4WD Mecanum korpusda **bitta plata — `UNO+WiFi R3 (ATmega328P + ESP8266)` + `L293D Shield V1`** yordamida (tashqi simsiz!) ko‘chada smartfon kamerasi, GPS, kompas va giroskop orqali **`A → B`** avtonom yurish, chiqindilarni **oflayn** aniqlab aniq koordinata bilan **Telegram Bot** ga yuborish va **2 ta alohida tarmoqdagi** qurilmalardan boshqarish tizimi.

---

## Arxitektura

```text
[Robot Smartfoni (4G + Wi-Fi Hotspot)]         [Operator PC / 2-Tel (alohida Wi-Fi/4G)]
  Android Chrome PWA (/robot)                    Google Maps / Leaflet (/operator)
  - GPS + Kompas + Giroskop (Fusion)             - A -> B marshrut chizish
  - Kamera: 5-sektor + COCO-SSD + Blob           - START / PAUZA / STOP / D-Pad / AUX
  - IndexedDB oflayn rasm navbati                - Chiqindi pinlari & Jonli kamera
        │                                                  │
        └───────────── HTTPS SSE + REST ───────────────────┘
                              │
                              ▼
               [Render HTTPS Relay Server :8095]
                 - /api/robot/drive & /api/bridge/poll
                 - SQLite DB + photos/ + GeoJSON eksport
                 - Telegram Bot sendPhoto + sendLocation
                              ▲
                              │ Wi-Fi Hotspot -> HTTPS Keep-Alive (~8 Hz)
                              ▼
               [UNO+WiFi R3 — ichki ESP8266]
                 - GPIO 4, 12, 13, 14 (AUX PWM)
                 - 750 ms watchdog -> STOP
                              │ Ichki PCB UART @ 115200 (DIP 1,2=ON, nol sim!)
                              ▼
               [UNO+WiFi R3 — ATmega328P + L293D + 4x TT Mecanum]
                 - 800 ms watchdog + HC-SR04 (A0/A1)
```

---

## Asosiy Fayllar

| Fayl | Vazifasi |
| --- | --- |
| `server.py` | FastAPI + SSE + SQLite + Telegram Relay server (qo‘shimcha `websockets`/`requests` siz!) |
| `store.py` | SQLite (`data/street_robot.db`) va `data/photos/` xotira, GeoJSON eksport |
| `telegram_client.py` | Sof stdlib Telegram Bot `sendPhoto` (multipart) + `sendLocation` + `sendMessage` |
| `static/robot.html` | Robot Android PWA (`/robot`): kamera/GPS/kompas-giroskop, plata holati, stol simulyatsiyasi |
| `static/operator.html` | Operator xarita paneli (`/operator`): `A→B` chizish, jonli kuzatuv, Telegram sozlamalari |
| `static/js/nav_engine.js` | WGS-84 Haversine/bearing, Gyro+Kompas+GPS fusion, Stanley CTE kontroller |
| `static/js/mission_fsm.js` | Holat mashinasi (`LITTER_PAUSE 1.2s`, `OBSTACLE_WAIT 4s`, `OBSTACLE_AVOID`, `SAFETY_STOP`) |
| `static/js/vision_engine.js` | 5-sektor yo‘l filtri + lazy `COCO-SSD` + yerdagi chiqindi blob detektori |
| `static/js/offline_queue.js` | 4G uzilganda chiqindi rasmlarini `IndexedDB` da saqlab avtomatik yuklash |
| `static/js/sim_world.js` | Stolda `A→B` GPS, virtual chiqindi/odam va 4G uzilishini sinash simulyatori |
| `run_server.bat` / `run_tunnel.bat` | Server va Cloudflare HTTPS tunnelni ishga tushirish |
| `../arduino_firmware/uno_l293d_omni/` | UNO+WiFi R3 ATmega328P motor firmvaresi (`Serial @ 115200`, `L293D`, `HC-SR04`) |
| `../arduino_firmware/esp8266_street_bridge/` | UNO+WiFi R3 ichki ESP8266 Wi-Fi HTTPS ko‘prigi (`~8 Hz` Keep-Alive + 4x AUX PWM) |
| `../cad/generate_phone_mount_dxf.py` | Mavjud `210×165 mm` fanera `P2_TOP_DECK` ga tushadigan 3 mm smartfon tutqich DXF |

---

## Ishga Tushirish (Bosqichma-bosqich)

### 1. Yagona `UNO+WiFi R3` platasiga firmvare yuklash (DIP kalitlar)
> **Muhim:** ESP8266 da Bluetooth/BLE yo‘q — plata smartfondagi **2.4 GHz Wi-Fi Hotspot** orqali Render HTTPS serveriga ulanadi (~8 Hz).

1. **ATmega328P yuklash:** DIP **`3, 4 = ON`** (qolganlari `OFF`). Arduino IDE da `Arduino Uno` tanlab `arduino_firmware/uno_l293d_omni/uno_l293d_omni.ino` ni yuklang.
2. **ESP8266 yuklash:** DIP **`5, 6, 7 = ON`** (qolganlari `OFF`). `Generic ESP8266 Module` (Flash `4MB`) tanlab `esp8266_street_bridge.ino` ni yuklang (`wifi_secrets.h` da Wi-Fi bo‘sh qolishi mumkin!).
3. **Ish rejimi:** DIP **`1, 2 = ON`** (qolganlari `OFF`) → ESP8266 va ATmega328P ichki `UART @ 115200` orqali simsiz ulanadi.
4. **Telefondan Wi-Fi sozlash (kod yuklamasdan!):** Wi-Fi saqlanmagan bo‘lsa, `15 s` da ulanolmasa, `30 s` uzilib qolsa yoki `GPIO 4` ni `GND` ga tekkizib `RST` bosilsa, plata ochiq **`StreetRobot-Setup`** Wi-Fi nuqtasini ochadi (LED **2 marta qisqa** miltillaydi). Telefondan ulanib **`http://192.168.4.1`** da 2.4 GHz Wi-Fi nomi/parolini kiriting va **Saqlash va Ulash** ni bosing (`EEPROM` ga saqlanadi).
5. **LED indikatorlari:** tez miltillash = Wi-Fi ulanmoqda · 2 marta qisqa = `StreetRobot-Setup` portali · sekin miltillash = Relay ulangan (`STOP`) · doimiy yonib turish = harakatlanmoqda.
6. **Quvvat:** `L293D Shield` dagi sariq **`PWR`** jumperini olib tashlang (`EXT_PWR` = `7.4V` motor batareyasi, `UNO DC IN` = `7–12V`).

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

### 4. Robot Smartfonini ulash (4G + Wi-Fi Hotspot)
1. Smartfonda **4G** va **2.4 GHz Wi-Fi Hotspot** ni yoqing (SSID/parol `wifi_secrets.h` bilan bir xil).
2. Android Chrome da `https://<relay>/robot` ni oching.
3. **📶 Plata Aloqasini Tekshirish** tugmasini bosing → **`Plata: Wi-Fi ON`** bo‘lishi kerak.
4. **Sensor + Kamera Yoqish** tugmasini bosing (kamera, GPS, kompas, giroskop va WakeLock faollashadi).

### 5. Stolda Simulyatsiya Testi (ko‘chaga chiqmasdan)
1. `/robot` da **Stol Simulyatsiyasi** → **SIM START (A→B)**.
2. `/operator` xaritada robot harakatini, virtual chiqindilar aniqlanganda `1.2 s` to‘xtab rasm olishini va Telegram ga **`sendPhoto` + `sendLocation`** kelishini tekshiring!
3. **GPS >12m Test** bosilganda darhol `SAFETY_STOP` ga o‘tishini, **4G Uzish Test** da esa robot yurishda davom etib rasmlarni `Navbat` (`IndexedDB`) da yig‘ishini tekshiring.

---

## Ko‘chada Sinashdan Oldin Tekshiruv Ro‘yxati
- [ ] `3 mm` fanera smartfon tutqich (`cad/phone_mount_3mm.dxf`) `P2_TOP_DECK` slotlariga mahkam o‘rnatilgan va kamera oynasi ochiq.
- [ ] Telefon ekrani yorqin va WakeLock faol.
- [ ] `/robot` da **GPS ±1.5–6 m**, **Plata: Wi-Fi ON**, **4G: ON**.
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
