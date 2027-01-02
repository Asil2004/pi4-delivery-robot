<div align="center">

# Pi 4 Delivery Robot — Avtonom 2D/3D SLAM & Navigatsiya

**`50 × 50 sm` og‘ir yuk tashuvchi robot uchun Raspberry Pi 4 (8 GB), LD19 360° LiDAR, HP60C 3D RGB-D va 4K QR/WebRTC asosidagi to‘liq avtonom yetkazib berish tizimi.**

[![Platform](https://img.shields.io/badge/Raspberry%20Pi%204-8GB%20RAM-C51A4A?logo=raspberrypi&logoColor=white)](pi4_delivery_dashboard/README.md)
[![LiDAR](https://img.shields.io/badge/LD19-360%C2%B0%20LiDAR%2010Hz-0EA5E9)](#asosiy-imkoniyatlar-va-amaliy-foyda)
[![Depth](https://img.shields.io/badge/HP60C-3D%20RGB--D-F97316)](#asosiy-imkoniyatlar-va-amaliy-foyda)
[![SLAM](https://img.shields.io/badge/SLAM-2D%20%2B%203D%20Isometric-10B981)](#asosiy-imkoniyatlar-va-amaliy-foyda)
[![Reloc](https://img.shields.io/badge/Localization-360%C2%B0%20~209ms-6366F1)](#asosiy-imkoniyatlar-va-amaliy-foyda)
[![Video](https://img.shields.io/badge/WebRTC-4K%20%2F%20QR-8B5CF6)](#asosiy-imkoniyatlar-va-amaliy-foyda)
[![Tests](https://img.shields.io/badge/Tests-30%2F30%20Passing-22C55E)](pi4_delivery_dashboard/test_delivery_logic.py)
[![Portal](https://img.shields.io/badge/GitHub%20Pages-Kirish%20Portali-0EA5E9?logo=githubpages&logoColor=white)](https://asil2004.github.io/pi4-delivery-robot/)

</div>

> **Nima uchun bu tizim kuchli?** G‘ildirak enkoderlari bo‘lmasa ham, robot **LD19 2D lazer** va **HP60C 3D kamera** ni birlashtirib xonani aniq xaritaga tushiradi, o‘z joyini **~0.2 soniyada 360°** topadi, **poldagi dog‘larga aldanmaydi**, odam yoki to‘siq chiqsa **sanab kutib**, yo‘qolmasa **avtomatik aylanib o‘tadi**.

---

## Asosiy Imkoniyatlar va Amaliy Foyda

| # | Yangilik / Imkoniyat | Texnik Yechim | Foydalanuvchiga Amaliy Foyda |
| :-: | :--- | :--- | :--- |
| 1 | **2D + 3D SLAM (`100×100 m`) va Real HP60C RGB Tekstura** | LD19 2D (`12 m` radius) + HP60C 3D + real RGB (`2000×2000`, `5 sm/katak`, `±50 m`, preallocated ROI + keshlangan `status()`); `map_locked=True` | Katta zavod/zal/koridorlarni **`100×100 m` (`10 000 m²`)** maydonda, **real rangli 2D/3D** ko‘rinishda skanerlab saqlaysiz; eski xaritalar avtomatik moslashadi |
| 2 | **360° Global Lokalizatsiya (`Joyimni Top (360°)`)** | 2 bosqichli qidiruv: bo‘sh xona bo‘ylab `48` nur × `36` burchak (`10°`) → Top-8 2D+3D balandlik tekshiruvi (`~209 ms`, `3 sm / 0.0°` takrorlanish) | Robotni qo‘lda ko‘tarib xonaning istalgan joyiga qo‘ysangiz ham, **qayerda va qaysi tomonga qarab turganini o‘zi avtomatik topadi** |
| 3 | **3D Izometrik Xarita & `HP60C 3D Boyitish`** | `3D Xarita (HP60C)` jonli oqimi, balandlik bo‘yicha ranglangan ustunlar (`<0.4 m` / `0.4–0.9 m` / `>0.9 m`), `50×50 sm` robot prizmasi | Stol oyoqlari, past qutilar va osilib turgan to‘siqlarni **2D chiziqlardan tashqari hajmli 3D ko‘rinishda** yaqqol ko‘rasiz |
| 4 | **To‘g‘ri Chiziqli Marshrut + `A*` + Stanley CTE** | Ochiq yo‘lda 2 nuqtali to‘g‘ri chiziq; to‘siqda `string-pulling` `A*` (`INFLATE_M = 0.38 m`), Stanley ko‘ndalang xatolik tuzatishi va pulsli burilish | Robot **zigzag qilib silkinmaydi**, `50×50 sm` korpusi bilan eshik va mebellardan **silliq, to‘g‘ri va xavfsiz** o‘tadi |
| 5 | **Dinamik To‘siq: Kutish va Aylanib O‘tish** | `5–10 s` (standart `7 s`, UI da `3–15 s`) sanash; vaqtinchalik `_dyn_until` (`25 s` TTL) qatlami; zarur bo‘lsa `0.60 s` orqaga chekinib `A*` chetlab o‘tish | Oldidan odam o‘tsa darhol qochib ketmaydi — **kutib turadi**, lekin quti/kreslo qolib ketsa **abadiy to‘xtab qolmaydi, o‘zi aylanib o‘tadi** (asosiy xarita buzilmaydi) |
| 6 | **Interaktiv Xarita Tozalagich** | `Avto-Tozalash` (`< 4` katakli shovqinlar), bosib/surib `O'chirgich` (`15 / 35 / 60 sm`), `10` qadamli `Ortga` (Undo) | Tasodifiy odam izlari yoki lazer nuqtalarini **qayta skanerlamasdan** bir necha bosishda tozalab, ideal xarita olasiz |
| 7 | **Keshsiz LD19 360° Radar & `15 sm` Bamper To‘xtashi** | Har aylanishda bufer tozalanadi (EMA kesh yo‘q); `FRONT_BUMPER_OFFSET = 0.25 m`, `stop_dist = 0.15 m`, `slow_dist = 0.45 m`, 3-kadrli median | Eskirgan "arvoh to‘siq"lar qolmaydi; to‘siq olingach **1 aylanishdayoq yo‘l ochiladi** va robot bamperi bilan **urilib ketmasdan `15 sm` da to‘xtaydi** |
| 8 | **Poldagi Dog‘larga Chidamli 5-Zona Ko‘rish** | `FloorVision` 3-qatlamli filtr: HP60C 3D `FLOOR` ustunligi + `3×3` Gaussian blur + `8 px` ketma-ketlik + 1-nurlik V-spike filtri | Poldagi soyalar, yoriqlar va dog‘larni **to‘siq deb adashmaydi**, robot keraksiz to‘xtashlarsiz tez va ishonchli yuradi |
| 9 | **QR Bekat Yetkazish & Pi 4 Optimizatsiya** | SVG/PNG/A4 QR generator, `stop_on_qr`, `FloorVision`/QR uxlash rejimi, `cv2.setNumThreads(2)`, `ffmpeg 640px / 12 FPS`; `5V PAST` vs `ISSIQ!` | Protsessor yuki **`88% → 46.8%` ga tushgan**, HP60C **`~3 → 7.9 FPS` ga oshgan**; tizim qizimasdan barqaror ishlaydi va devordagi QR bekatni ko‘rib aniq to‘xtaydi |
| 10 | **To‘g‘ridan-to‘g‘ri Pi 4 GPIO (`lgpio`) BTS7960 Boshqaruvi** | `gpio_motors.py` (`GPIO 17,27/22,23`, `RPWM`/`LPWM`), `auto` / `gpio` / `esp32` rejim, shoot-through blok, `0.75 s` watchdog, `atexit`/`stop()` tozalash va UI `Chap/O'ng teskari`, `Chap↔O'ng` | **ESP32 siz** ham to‘g‘ridan-to‘g‘ri Pi 4 dan motor boshqarish mumkin; buyruq yo‘q paytda barcha pinlar qattiq **`Output LOW (0V)`** da turadi va noto‘g‘ri ulangan motor simini qayta ulamasdan 1 bosishda to‘g‘rilaysiz |
| 11 | **Ko‘p Xaritalar Kutubxonasi (`saved_maps/`)** | `save_map_as`, `select_map`, `new_map`, `delete_map`, `index.json`; mavjud `room_map.npz` avtomatik `Asosiy xona` ga ko‘chiriladi | Yangi xonani skanerlaganda **eski xarita va bekatlar o‘chib ketmaydi** — istalgan xonani 1 bosishda tanlab, o‘z nuqtalari bilan ishlatasiz |
| 12 | **Zich Rangli 3D Bulut (1-usul · WebGL 360° + `.PLY`)** | `dense_3d.py` (`2.5 sm` voksel-o‘rtachalash, pol filtri, `LD19` konturi, robot yo‘li, `dense_cloud.npz`), `/api/dense3d/*` API, panel ichidagi `3D Bulut (360°)` WebGL 60 FPS ko‘ruvchi (Canvas 2D zaxira) | Brauzer/planshet ichida **xonani 360° aylantirib ko‘rasiz**, `3D Kadr Olish` / `Avto 360° Scan` / `To'liq Xona Scan` bilan jonli boyitasiz va **`room_3d_cloud.ply`** ni CloudCompare/Blender ga yuklab olasiz |
| 13 | **DeepFleet Graph-Floor (GF · ST-GNN + Temporal Attention)** | `graph_floor.py` (sof NumPy, `1.1–1.8 ms`): `T=12` Multi-Head Temporal Self-Attention + `2-Hop` Edge-Aware Spatial GAT, bottleneck aniqlash, onlayn BCE SGD o‘rganish, peer/fleet koordinatsiya va xavf-vaznli `A*` | Katta **`60–100 m`** maydonlarda tirbandlik va tor yo‘laklarni **oldindan bashorat qiladi**, to‘siqli/band yo‘lakni (`risk=1.00`) o‘zi aylanib bo‘sh yo‘lakdan (`risk=0.27`) yuradi va **2+ robot** uchun tayyor |

---

## Yangiliklar Tarixi (Changelog)

> Har bir yangi funksiya, tuzatish va optimizatsiya ushbu bo‘limga **amaliy foydasi va o‘lchangan natijasi** bilan qo‘shib boriladi.

| Sana | Yangilik / O‘zgarish | Amaliy Foyda va Natija |
| :--- | :--- | :--- |
| **2027-01-02** | **DeepFleet Graph-Floor (GF · ST-GNN + Temporal Attention) moduli qo‘shildi (`graph_floor.py`, `slam_map.py`, `server.py`, `index.html`)** | PyTorch siz sof NumPy `T=12` Multi-Head Temporal Attention + `2-Hop` Edge-Aware Spatial GAT (`1.09–1.82 ms`), bottleneck aniqlash, onlayn BCE SGD o‘rganish, `/api/graph_floor*` API, `Peer Robot Test` va xavf-vaznli `A*` marshrutlash (`risk_A=1.00` → bo‘sh `B=0.27` dan avtomatik aylanish); **`30/30 ALL_TESTS_PASSED`** |
| **2026-12-29** | **Tez harakatda SLAM siljishini tuzatish (`9.5 Hz`, 4-bosqichli `FAST_INT` matcher + bo‘shliq jarimasi + `mapping` avto-relokalizatsiya)** | Tezlik bashorati (`_vx, _vy, _omega`), `_free_deep` bo‘shliq-jarimali va devordan-kesib-o‘tish filtri, keng `±1.50 m / ±90°` Stage 4 tiklash, `mapping` rejimida ham avto-relokalizatsiya va `FAST_INT` ROI-kesh optimizatsiyasi qo‘shildi; Pi 4 tezligi **`142.8 ms → 30.1 ms`** (`4.7×` tezroq), jonli Stage 4 bilan **`326.4 ms → 54.5 ms`**, `0.45 m/skan` va `1.15 m` koridor siljishida **`0.5–2.8 sm / 0.0–0.1°`** aniqlik; **`27/27 ALL_TESTS_PASSED`** |
| **2026-12-29** | **1-usul Zich Rangli 3D Bulut + WebGL 360° Ko‘ruvchi tizimga to‘liq qo‘shildi (`dense_3d.py`, `server.py`, `index.html`)** | `3D Bulut (360°)` tabi, `3D Kadr Olish`, `Avto 360° Scan`, `To'liq Xona Scan`, `Pol rangini qo'shish`, `Z` kesim, `LD19`/yo‘l qatlamlari va `.PLY` eksport jonli Pi 4 paneliga qo‘shildi; **`51 237` voksel** (`18` kadr, `7.11×7.32×1.89 m`) oldindan yuklandi, **`25/25 ALL_TESTS_PASSED`** |
| **2026-12-29** | **3 ta realistik 3D/RGB xarita tizimi namunalari (`/api/depth/rgbd_bundle`, `build_3d_samples.py`)** | Jonli Pi 4 dan `8` ta sinxron kadr (`91 754` xom nuqta → `25 771` ta `2.5 sm` voksel, `q=0.65–0.68`) asosida: **(1)** Zich 3D `.ply` + 360° interaktiv ko‘ruvchi, **(2)** `1.5 sm/px` 2D ortofoto + Street-View `#1..#8`, **(3)** Nerfstudio/3DGS dataset (`det(R)=1.0000`, `RTX 2050 4GB` ga tayyor) yaratildi |
| **2026-12-29** | **`100×100 m` SLAM (`±50 m`), LD19 `12 m` radius va HP60C Real RGB 2D/3D xarita** | Grid `2000×2000` (`10 000 m²`, `RAM 7.6%`), LD19 `max_range 6 m → 12 m` (to‘liq apparat radiusi), `color_bgr` + `has_color` bilan 2D/3D izometrik xaritaga HP60C real ranglari (`Reallik (HP60C RGB)` tugmasi); Pi 4 da `22/22 ALL_TESTS_PASSED`, `map.jpg` va `map3d.jpg` `200 OK` |
| **2026-12-29** | **SLAM maydoni `9×` kattalashtirildi: `20×20 m → 60×60 m` (`±30 m`, `1200×1200`)** | Katta xona va koridorlar `5 sm` aniqlikda to‘liq sig‘adi (`3600 m²`), mahalliy ROI `_integrate_2d()` va bounding-box blur bilan tezlik saqlandi (`RAM 6.2%`), eski `400×400` xaritalar markazdan avtomatik moslashadi (`_fit_grid_array`); `22/22 ALL_TESTS_PASSED` |
| **2026-12-29** | **Ko‘p xaritalar kutubxonasi (`saved_maps/`, `+ Yangi Xarita`, `Nom bilan saqlash`, `Tanlash`)** | Bir nechta xonani alohida saqlash va 1 bosishda almashtirish (`asosiy_xona` avto-migratsiyasi, alohida `waypoints`, `_list_maps_locked()` deadlock tuzatilishi); oflayn testlar **`21/21 ALL_TESTS_PASSED`** |
| **2026-12-29** | **PWA (Android / iOS / PC) va planshetlar uchun `qalqon1` IP standarti** | [GitHub Pages portali](https://asil2004.github.io/pi4-delivery-robot/) va Pi 4 paneli uchun maxsus ikonkalar (`192`/`512`/maskable SVG+PNG), `manifest.webmanifest`, oflayn Service Worker va **"Ilovani o‘rnatish (PWA)"** tugmasi qo‘shildi; Android planshetlarda `.local` ishlamasligi sababli `10.240.78.199:8090` standart qilindi |
| **2026-12-29** | **Doimiy GitHub Pages kirish portali (`docs/index.html`)** | [asil2004.github.io/pi4-delivery-robot](https://asil2004.github.io/pi4-delivery-robot/) orqali IP eslab qolmasdan 1 bosishda `pi4.local:8090`, Tailscale (`100.96.185.127:8090`) va saqlangan LAN IP (`?ip=...&go=1`) ga kirish imkoniyati; motor boshqaruvi xavfsiz shaxsiy tarmoqda qoladi |
| **2026-12-27** | **Smartfon + GPS + Chiqindi Aniqlash + Telegram Bot (`street_robot/`)** | Mavjud `210×165 mm` 4WD Mecanum korpus uchun Android Chrome PWA (`/robot`), Operator Leaflet xaritasi (`/operator`), Python Relay + SQLite + Telegram `sendPhoto`/`sendLocation` server, Dual-Bridge ESP32-S3 firmvare (BLE asosiy + Wi-Fi HTTPS zaxira), oflayn `IndexedDB` navbat, stol simulyatori va `3 mm` fanera smartfon tutqich DXF qo‘shildi |
| **2026-12-28** | **`To'siq (HP60C)` (`FloorVision`) talabga ko‘ra uyg‘otish tuzatildi** | `touch()` va oqim kutish sikli tuzatildi: boshqa tablarda CPU tejab uxlaydi, **`To'siq (HP60C)`** bosilishi bilan darhol jonli RGB+3D kadr chiqadi (`200 OK`, `~29 KB` JPEG, `1.8 ms`); LD19 (`0.69 m`) va HP60C (`0.70 m`) 1 sm aniqlikda mos |
| **2026-12-28** | **To‘g‘ridan-to‘g‘ri Pi 4 GPIO (`lgpio`) BTS7960 drayveri (`gpio_motors.py`)** | ESP32 siz `RPWM`/`LPWM` (`GPIO 17, 27, 22, 23`, boot-safe `LOW`) orqali ishlash, shoot-through himoyasi, `0.75 s` watchdog va UI yo‘nalish almashtirgichi qo‘shildi; Pi 4 da `20/20` test o‘tdi va barcha 4 pin `op -- pd \| lo` (`0V`) da tasdiqlandi |
| **2026-12-25** | **README vitrina va Changelog bo‘limi** | Barcha imkoniyatlar, o‘lchangan ko‘rsatkichlar va ularning real foydasi bitta sahifada jamlandi; har bir keyingi yangilanish shu yerga qo‘shiladi |
| **2026-12-25** | **GitHub repository yaratildi (`pi4-delivery-robot`)** | `pi4_delivery_dashboard/`, firmware, CAD va ROS 2 Docker muhiti xavfsiz `.gitignore` (maxfiy `wifi_secrets.h` siz) bilan versiya nazoratiga olindi |
| **2026-12-25** | **Interaktiv xarita tozalagich (`Avto-Tozalash`, `O'chirgich`, `Ortga`)** | Xaritani qayta skanerlamasdan keraksiz shovqin nuqtalarini o‘chirish va 10 qadamgacha bekor qilish imkoniyati qo‘shildi |
| **2026-12-25** | **360° Global Lokalizatsiya + 3D Izometrik Xarita (`HP60C`)** | Tayyor xaritada robot joyi va burchagi **`~209 ms`** da (`3 sm / 0.0°` takrorlanish) avtomatik topiladi; `3D Xarita (HP60C)` da to‘siqlar balandligi ko‘rinadi |
| **2026-12-25** | **Poldagi dog‘larni filtrlash (3-qatlamli `FloorVision`)** | Poldagi dog‘/soya/chiziqlar to‘siq sifatida olinmaydi — jonli testda barcha 5 zona `100%` bo‘sh, `0` ta soxta V-spike (`18.5 ms`) |
| **2026-12-25** | **Doimiy xarita qulfi (`SAQLANGAN`) + Keshsiz LD19 + CPU optimizatsiyasi** | Saqlangan xarita himoyalandi; LD19 keshsiz yangilanadi (`0.8 m → 4.74 m` 1 aylanishda); **Pi 4 CPU `88% → 46.8%`**, **HP60C `~3 → 7.9 FPS`**, soxta `ISSIQ!` ogohlantirishi tuzatildi |
| **2026-12-25** | **Dinamik to‘siqda `5–10 s` kutish va avtomatik aylanib o‘tish** | 4 ta navigatsiya xatosi tuzatildi (`start_free_w`, jitter histerezis, `0.60 s` orqaga chekinish, jonli taymer); asosiy xaritani buzmasdan `_dyn_until` (`25 s`) bilan chetlab o‘tadi |
| **2026-12-25** | **To‘g‘ri chiziqli marshrut, `string-pulling A*`, Stanley CTE va pulsli burilish** | `12` zigzag nuqta → `4` to‘g‘ri segmentga qisqardi; `50×50 sm` robot silliq va aniq (`<=0.22 m` yetib borish) harakatlanadi |
| **2026-12-25** | **`15 sm` bamper to‘xtashi va avtonom SLAM xarita aniqligi** | LD19 (`0.63 m`) va HP60C (`0.60 m`) o‘lchovi 3 sm aniqlikda moslashtirildi; `±30°/±4°` skan-moslashtirish va `32` nuqtali avto-skanda `match_q = 0.54–0.68` |

---

## Repozitoriy Tuzilmasi

- **`pi4_delivery_dashboard/`** — asosiy Raspberry Pi 4 (8 GB) boshqaruv paneli: **LD19 360° LiDAR + HP60C 3D RGB-D + 4K WebRTC/QR**, **2D+3D SLAM**, **360° Global Lokalizatsiya**, **3D Izometrik Xarita**, to‘g‘ri chiziqli `A*` navigatsiya, `7 s` kutib aylanib o‘tish va xarita tozalagich. Batafsil: [pi4_delivery_dashboard/README.md](pi4_delivery_dashboard/README.md).
- **`arduino_firmware/`** — ESP32 / Arduino UNO / ESP32-S3 motor va kamera firmvare kodlari (`wifi_secrets.h` `.gitignore` orqali chiqarib tashlangan).
- **`cad/` & `blender_model/`** — lazer kesish (DXF) va 3D modellar.
- **`amr_sim/` & `hp60c_pc_test/`** — simulyatsiya va HP60C kompyuter testlari.
- **`docker/`, `ros2_ws/`, `scripts/`, `pc_viz/`, `maps/`** — ROS 2 Humble 2D SLAM Docker muhiti (quyidagi bo‘lim).

---

## Tekshiruv va Test

Barcha asosiy navigatsiya, SLAM (`100×100 m`, `12 m` LD19, `9.5 Hz` `FAST_INT` tez harakat moslash, HP60C RGB), **Graph-Floor (GF · ST-GNN + Temporal Attention)**, ko‘p xaritalar kutubxonasi, zich 3D bulut (`.PLY` + WebGL), lokalizatsiya, xarita tozalash, GPIO motor himoyasi va ko‘rish mantiqlari motorlarsiz oflayn testlar bilan tekshiriladi (**`30/30 ALL_TESTS_PASSED`**):

```bash
cd pi4_delivery_dashboard
python3 test_delivery_logic.py
```

---

# LDRobot LD19 + Raspberry Pi 4 (8GB) — ROS 2 Humble 2D SLAM Tizimi

Ushbu loyiha **Raspberry Pi OS Lite (64-bit)** o‘rnatilgan **Raspberry Pi 4 (8GB)** va **LDRobot LD19** 2D LiDAR sensori yordamida (g‘ildirak enkoderlari va shassisiz ham) real vaqtda **2D SLAM xarita** qurish uchun tayyor Docker + ROS 2 Humble yechimidir.

---

## 1. Tizim Arxitekturasi va TF Daraxti

G‘ildirak odometriyasi bo‘lmagani uchun `slam_toolbox` ga zarur bo‘lgan `odom -> base_link` transformatsiyasini **RTAB-Map (`rtabmap_odom/icp_odometry`)** tuguni faqat LD19 lazer skanlaridan 2D ICP (*Iterative Closest Point*) orqali hisoblaydi.

```text
[LD19 USB-UART]
       │ /scan (Best Effort)
       ▼
[ldlidar_stl_ros2_node] ──► [icp_odometry (2D 3DoF)] ──► /odom + TF (odom -> base_link)
       │                                                       │
       │ /scan                                                 ▼
       └──────────────────────────────────────────────► [slam_toolbox (online_async)]
                                                               │
                                                               ├──► /map + TF (map -> odom)
                                                               ▼
                                                        [foxglove_bridge :8765] ──► Windows PC (Foxglove / RViz2)
```

**TF daraxti:**
`map` ──► `odom` (`slam_toolbox`) ──► `base_link` (`icp_odometry`) ──► `base_laser` (`static_transform_publisher`)

---

## 2. Loyiha Tuzilmasi

- `docker/Dockerfile` — `osrf/ros:humble-ros-base` (`arm64`), `ldlidar_stl_ros2`, `slam_toolbox`, `rtabmap_odom`, `nav2_map_server`, `foxglove_bridge`, `rmw_cyclonedds_cpp`.
- `docker/docker-compose.yml` — Pi 4 da butun SLAM stekini `host` tarmog‘i bilan ishga tushiradi.
- `docker/cyclonedds.xml` — CycloneDDS tarmoq sozlamasi.
- `ros2_ws/src/ld19_slam_bringup/` — asosiy ROS 2 launch fayllari (`slam_2d.launch.py`, `ld19_only.launch.py`) va `slam_toolbox_params.yaml`, `rviz_slam.rviz`.
- `scripts/setup_rpi.sh` — 64-bit tekshiruvi, Docker o‘rnatish, `dialout` va LD19 `udev` qoidasi (`/dev/ldlidar`).
- `scripts/save_map.sh` — qurilgan xaritani `maps/` papkasiga `.pgm` + `.yaml` qilib saqlash.
- `scripts/check_health.sh` — serial port, tugunlar, `/scan`, `/odom` va TF zanjirini tekshirish.
- `pc_viz/foxglove_layout.json` — Windows PC dagi Foxglove Studio uchun tayyor 2D SLAM ko‘rinish shabloni.
- `pc_viz/docker-compose.rviz.yml` — Linux / WSL2 kompyuterda RViz2 ni tez ishga tushirish.

---

## 3. Raspberry Pi 4 (OS Lite 64-bit) ga O‘rnatish

### 3.1. 64-bit OS tekshiruvi
Raspberry Pi ga SSH orqali kiring va arxitekturani tekshiring:

```bash
uname -m
```

Natija **`aarch64`** bo‘lishi shart. Agar `armv7l` chiqsa, bu 32-bit OS — Raspberry Pi Imager orqali **Raspberry Pi OS Lite (64-bit)** yozing.

### 3.2. Loyihani Windows PC dan Raspberry Pi ga ko‘chirish
Windows PowerShell orqali (`<PI_USER>` va `<PI_IP>` ni o‘zingiznikiga almashtiring):

```powershell
scp -r d:\antigravity\ROS2 <PI_USER>@<PI_IP>:~/ld19_slam
```

### 3.3. Bir martalik sozlash (Raspberry Pi da)
```bash
cd ~/ld19_slam
bash scripts/setup_rpi.sh
sudo reboot
```

Qayta yongandan so‘ng LD19 ni USB orqali ulang va portni tekshiring:

```bash
ls -l /dev/ldlidar /dev/ttyUSB*
```

> Eslatma: Agar LD19 boshqa USB adapterda `/dev/ttyUSB0` da ko‘rinsa va `/dev/ldlidar` chiqmasa ham tizim sukut bo‘yicha `/dev/ttyUSB0` dan foydalanadi. Agar `/dev/ldlidar` yaratilgan bo‘lsa, `LD19_PORT=/dev/ldlidar` qilib ishlatishingiz mumkin.

---

## 4. Docker Obrazini Yig‘ish va 2D SLAM ni Ishga Tushirish

```bash
cd ~/ld19_slam
docker compose -f docker/docker-compose.yml build
docker compose -f docker/docker-compose.yml up -d
```

Loglarni kuzatish:

```bash
docker compose -f docker/docker-compose.yml logs -f
```

Tizim sog‘lig‘ini tekshirish (LD19, `/scan`, `/odom` va TF):

```bash
bash scripts/check_health.sh
```

Agar port `/dev/ldlidar` yoki `/dev/ttyUSB1` bo‘lsa:

```bash
LD19_PORT=/dev/ldlidar docker compose -f docker/docker-compose.yml up -d
```

---

## 5. Windows PC da Jonli Xaritani Ko‘rish

### 1-usul (Eng oson, 10 soniyada): Foxglove Studio
Windows kompyuterda ROS 2 o‘rnatish shart emas:
1. Brauzerda **[https://app.foxglove.dev](https://app.foxglove.dev)** (yoki Foxglove Desktop ilovasini) oching.
2. **Open connection** → **Foxglove WebSocket** ni tanlang.
3. URL qismiga Raspberry Pi IP manzilini kiriting:
   ```text
   ws://<PI_IP>:8765
   ```
4. Yuqori o‘ng burchakdagi **Layout** menyusidan **Import from file...** ni bosib, kompyuteringizdagi `pc_viz/foxglove_layout.json` faylini yuklang.
5. Darhol jonli `/map`, qizil `/scan` nuqtalari, `/odom` o‘qi va TF ramkalari ko‘rinadi.

### 2-usul (Klassik RViz2 — WSL2 Ubuntu 22.04 / Linux PC uchun)
PC va Raspberry Pi bir Wi-Fi tarmoqda va bir xil `ROS_DOMAIN_ID=0` da bo‘lishi kerak:

```bash
cd ~/ld19_slam/pc_viz
xhost +local:docker
docker compose -f docker-compose.rviz.yml up
```

*(Agar Wi-Fi router UDP multicast ni bloklasa, `docker/cyclonedds.xml` faylidagi `<Peers>` izohini ochib, Pi va PC IP manzillarini yozib qo‘ying).*

---

## 6. Qo‘lda Ko‘tarib Yurib Sifatli Xarita Chizish Qoidalari

Hozir shassi/motor bo‘lmagani uchun LD19 + Pi 4 ni qo‘lda yoki karton/plastmassa taglikda (powerbank bilan) olib yurasiz:
1. **Gorizontal ushlang:** LD19 tekisligi polga parallel bo‘lsin (egilmasin — `icp_odometry` 2D tekislikda ishlaydi).
2. **Boshlang‘ich `360°` joyida turing:** Tizim yongach 3–5 soniya joyingizda turing yoki juda sekin aylaning, shunda boshlang‘ich devorlar aniq yopiladi.
3. **Sekin yurish va sekin burilish:** Ayniqsa burchaklarda keskin burilmang; 0.2–0.4 m/s tezlikda yuring.
4. **O‘zingizni skanlamang:** LD19 ni tanangizdan biroz oldinroq/yuqoriroq tuting, aks holda `icp_odometry` sizning kiyimingizni "harakatlanmayotgan devor" deb o‘ylab qolishi mumkin.
5. **Halqa yopish (*Loop Closure*):** Xonani aylanib chiqqach, boshlagan joyingizga qayting — `slam_toolbox` to‘plangan drift xatosini avtomatik tuzatadi.

---

## 7. Xaritani Saqlash

Xarita tayyor bo‘lgach, Raspberry Pi da quyidagini bajaring:

```bash
cd ~/ld19_slam
bash scripts/save_map.sh mening_xonam
```

Natijada `maps/mening_xonam.pgm` (rasm) va `maps/mening_xonam.yaml` (metama’lumot) fayllari saqlanadi. Keyinchalik bu fayllar **Nav2** avtonom navigatsiyasida ishlatiladi.

---

## 8. Muammolarni Bartaraf Etish

- **`/dev/ttyUSB0` topilmadi:** `lsusb` orqali CP2102 (`10c4:ea60`) ko‘rinayotganini tekshiring; ma’lumot uzatuvchi sifatli USB kabel ishlating (faqat zaryadlovchi kabel ishlamaydi).
- **Foxglove ulanmayapti:** Raspberry Pi firewall (`ufw`) yoqilgan bo‘lsa `8765` portni oching (`sudo ufw allow 8765/tcp`), va Pi bilan PC bir Wi-Fi tarmoqda ekanini tekshiring.
- **Tizimni to‘xtatish:**
  ```bash
  docker compose -f docker/docker-compose.yml down
  ```
- **Keyingi bosqich (shassi va motorlar qo‘shilganda):** `slam_2d.launch.py` dagi `icp_odometry` o‘rniga (yoki `ekf_node` bilan birga) g‘ildirak enkoderlaridan keladigan `/odom` ulanadi va `nav2_bringup` qo‘shiladi.
