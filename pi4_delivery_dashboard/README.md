# Pi 4 Delivery Robot Dashboard (LD19 360° + HP60C 3D + 4K QR)

**`50 × 50 sm`** o‘lchamli avtonom yetkazib beruvchi robot uchun Raspberry Pi 4 (8 GB) asosidagi boshqaruv paneli, **2D + 3D SLAM**, **360° Global Lokalizatsiya**, **to‘g‘ri chiziqli `A*` navigatsiya** va **QR bekat** tizimi.

---

## Apparat Konfiguratsiyasi

- **Asosiy plata:** Raspberry Pi 4 Model B (8 GB RAM) + aktiv sovitish ventilyatori
- **Shassi:** `50 × 50 sm` differential-drive (`INFLATE_M = 0.38 m`), 12V 20Ah akkumulyator
- **2D LiDAR:** **LDRobot LD19 360°** — Pi 4 **Pin 10 (`GPIO 15 / RXD0`)**, `/dev/serial0` @ `230400` baud (~`10 Hz`, CRC-8 tekshiruv, to‘liq **`12 m` radius / `24 m` diametr**). Old bamperdan `0.25 m` orqada (`FRONT_BUMPER_OFFSET = 0.25`).
- **3D RGB-D kamera:** **Angstrong Nuwa-HP60C** — `/dev/video0`, `640×480`, old temir bamperda (`height=0.096 m`, `pitch=+11.5°`, `roll=-4.4°`).
- **4K USB kamera:** `/dev/video2`, `1280×720 @ 30 FPS`, WebRTC H.264 (`640px / 12 FPS`, port `8889`) — kuzatuv va devordagi QR kodlarni o‘qish.
- **Motor kontroller (2 rejim):**
  - **ESP32 + 2× BTS7960 (IBT-2)** — `/dev/ttyUSB0` @ `115200` baud; yoki
  - **To‘g‘ridan-to‘g‘ri Pi 4 GPIO (`lgpio`, `RPWM`/`LPWM`)** — `GPIO 17, 27` (chap `Pin 11, 13`) va `GPIO 22, 23` (o‘ng `Pin 15, 16`), `Pin 14 = GND` (bootda default `LOW`, `0.75 s` watchdog, shoot-through himoyasi). `motor_cfg.json` yoki `--motor-driver gpio|esp32|auto` orqali tanlanadi.

> **Quvvat eslatmasi:** 3 ta sensor bir vaqtda Pi 4 ning 5V shinasidan ulanganda `undervoltage` (`throttled=0x50005`) kuzatilishi mumkin. Barqaror ishlash uchun LD19 `5V` simini alohida `5.15–5.20 V` DC-DC buck dan (umumiy `GND` bilan) ulash tavsiya etiladi.

---

## Asosiy Fayllar

| Fayl | Vazifasi |
| --- | --- |
| `server.py` | HTTP/MJPEG/API server (`:8090`), `SafetyLoop`, `LidarGuard` (`stop_dist=0.15 m`), `SystemMonitor`, `EspBridge` / `GpioMotorBridge` tanlovi (`--motor-driver`) |
| `gpio_motors.py` | To‘g‘ridan-to‘g‘ri Pi 4 GPIO (`lgpio`) orqali 2× BTS7960 drayveri (`GPIO 17,27/22,23`, doimiy `LOW`, shoot-through himoyasi, `0.75 s` watchdog, `invert`/`swap`) |
| `slam_map.py` | 2D (LD19) + 3D (HP60C) Occupancy Grid SLAM, ko‘p xaritalar kutubxonasi (`saved_maps/`), `map_locked`, **360° Global Lokalizatsiya**, `jpeg_3d()` izometrik xarita, `string-pulling` A\*, Stanley CTE, pulsli burilish, `3–15 s` kutib aylanib o‘tish, `O'chirgich` / `Avto-Tozalash` / `Ortga` |
| `ld19_lidar.py` | Native LD19 `0x54 0x2C` CRC-8 drayveri, 3-nurlik despike (**keshsiz** har aylanishda tozalanadi), VFH va 360° radar JPEG |
| `depth_cam.py` | HP60C V4L2/OpenCV chuqurlik + RGB drayveri |
| `perception.py` | 3D pol/to‘siq/chuqurlik/yuqori (`OBSTACLE + HIGH`, `0.08–1.80 m`) ajratish va shovqin filtri |
| `floor_vision.py` | 5-zona HP60C RGB+3D pol/devor ajratish, poldagi dog‘larga chidamli 3-qatlamli filtr (`FLOOR` ustunligi + `3×3` blur + `8 px` ketma-ketlik + 1-nurlik V-spike filtri) |
| `qr_stations.py` | QR kod generatsiya (SVG, PNG, A4 chop etish) va 4K/HP60C QR aniqlash |
| `delivery.py` | `A → B` QR bekat yetkazib berish FSM (`stop_on_qr`, anti-oscillation, PWM ramp) |
| `webrtc_pub.py` | `ffmpeg` + MediaMTX orqali yengil WebRTC H.264 oqim (`640px / 12 FPS`) |
| `rgb_cam.py` | 4K USB kamera drayveri |
| `calib.py`, `markers.py`, `speech.py` | Motor kalibrovkasi, ixtiyoriy AprilTag, o‘zbekcha TTS (`espeak-ng`) |
| `index.html` | Veb boshqaruv paneli (`SLAM Xarita`, `3D Xarita (HP60C)`, `360° LiDAR`, `To'siq (HP60C)`, `4K & QR`, `Xarita & SLAM`, `QR Bekatlar`, `Sozlamalar`) |
| `test_delivery_logic.py` | Oflayn unit va simulyatsiya testlari (motorlarga tegmaydi) |

---

## Asosiy Imkoniyatlar

- **Gibrid himoya (`MODE=hybrid`) va `15 sm` bamper to‘xtashi:** `FRONT_BUMPER_OFFSET = 0.25 m` tufayli LD19 masofasi old bamperdan o‘lchanadi (`stop_dist=0.15 m`, `slow_dist=0.45 m`, 3-kadrli median tasdiq).
- **Keshsiz LD19 360° radar:** aylanishlararo `_ema_bins` olib tashlangan — har bir aylanish yakunida bufer tozalanadi va faqat shu lahzadagi `valid` nuqtalar chiziladi.
- **2D + 3D SLAM va Xaritani Qulflash (`SAQLANGAN`):** `Saqlash` dan so‘ng xarita `map_locked=True` holatiga o‘tadi va keyingi skanlar `room_map.npz` ni o‘zgartirmaydi (faqat `Xarita Yaratish` yoki `Tozalash` bosilganda ochiladi).
- **Ko‘p Xaritalar Kutubxonasi (`saved_maps/`):** `+ Yangi Xarita`, `Nom bilan saqlash` va `Tanlash` orqali bir nechta xonani alohida saqlab (har birining o‘z 2D/3D xaritasi va nuqtalari bilan) 1 bosishda almashtirish mumkin; mavjud `room_map.npz` avtomatik `Asosiy xona` ga ko‘chiriladi.
- **360° Global Lokalizatsiya (`Joyimni Top (360°)`):** tayyor xaritada robot qayerda va qaysi burchakda turganini LD19 2D + HP60C 3D balandlik bo‘yicha avtomatik topadi; xaritada jonli yashil LD19 nuqtalari chiziladi.
- **3D Izometrik Xarita (`3D Xarita (HP60C)`) & `HP60C 3D Boyitish`:** devorlar, `<0.4 m` / `0.4–0.9 m` / `>0.9 m` HP60C ustunlari, `50×50 sm` robot prizmasi va jonli LD19 halqasi.
- **To‘g‘ri chiziqli marshrut va aylanib o‘tish:** ochiq yo‘lda 2 nuqtali to‘g‘ri chiziq; to‘siqda `string-pulling` A\*, Stanley CTE va pulsli burilish. Dinamik to‘siqda **`5–10 s` (standart `7 s`, UI da `3–15 s`)** sanab kutadi; yo‘qolmasa vaqtinchalik `_dyn_until` (`25 s` TTL) qatlamiga yozib, zarur bo‘lsa `0.60 s` orqaga chekinib yon tomondan `A*` bilan aylanib o‘tadi.
- **Xaritani tozalash:** `Avto-Tozalash` (`< 4` katakli shovqinlar), bosib/surib `O'chirgich` (`15 / 35 / 60 sm`) va `10` qadamli `Ortga` (Undo).
- **CPU optimizatsiyasi:** `FloorVision` va `QR` detektor keraksiz paytda uxlaydi, `cv2.setNumThreads(2)`, `ffmpeg` `640px / 12 FPS`; false `ISSIQ!` ogohlantirishi `5V PAST` dan ajratilgan.

---

## Ishga Tushirish va Test

```bash
# Panelni ishga tushirish
python3 server.py --host 0.0.0.0 --port 8090 --depth-width 640 --depth-grid 240 --cam4k-preset 720p --serial-port /dev/ttyUSB0

# Oflayn unit testlar (motorlarga tegmaydi)
python3 test_delivery_logic.py
```

Brauzerda ochish: `http://<PI_IP>:8090`
