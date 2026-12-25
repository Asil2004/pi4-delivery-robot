# Pi 4 Delivery Robot — 2D/3D SLAM, LD19 + HP60C + 4K & ROS 2

Ushbu repository **`50 × 50 sm`** avtonom yetkazib beruvchi robot uchun to‘liq dasturiy, apparat (firmware), CAD va ROS 2 ishchi muhitini o‘z ichiga oladi.

## Repozitoriy Tuzilmasi

- **`pi4_delivery_dashboard/`** — asosiy Raspberry Pi 4 (8 GB) boshqaruv paneli: **LD19 360° LiDAR + HP60C 3D RGB-D + 4K WebRTC/QR**, **2D+3D SLAM**, **360° Global Lokalizatsiya**, **3D Izometrik Xarita**, to‘g‘ri chiziqli `A*` navigatsiya, `7 s` kutib aylanib o‘tish va xarita tozalagich. Batafsil: [pi4_delivery_dashboard/README.md](pi4_delivery_dashboard/README.md).
- **`arduino_firmware/`** — ESP32 / Arduino UNO / ESP32-S3 motor va kamera firmvare kodlari (`wifi_secrets.h` `.gitignore` orqali chiqarib tashlangan).
- **`cad/` & `blender_model/`** — lazer kesish (DXF) va 3D modellar.
- **`amr_sim/` & `hp60c_pc_test/`** — simulyatsiya va HP60C kompyuter testlari.
- **`docker/`, `ros2_ws/`, `scripts/`, `pc_viz/`, `maps/`** — ROS 2 Humble 2D SLAM Docker muhiti (quyidagi bo‘lim).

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
