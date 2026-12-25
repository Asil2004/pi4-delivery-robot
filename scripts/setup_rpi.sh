#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

echo "=== Raspberry Pi 4 (8GB) AMR Auto-Start & Setup ==="

ARCH="$(uname -m)"
if [ "$ARCH" != "aarch64" ]; then
    echo "[XATO] Aniqlangan arxitektura: $ARCH"
    echo "ROS 2 Humble Docker obrazi 64-bit OS (aarch64) talab qiladi."
    exit 1
fi
echo "[OK] 64-bit ARM arxitektura tasdiqlandi: $ARCH"

if ! command -v docker >/dev/null 2>&1; then
    echo "[INFO] Docker o'rnatilmoqda..."
    if ! curl -fsSL https://get.docker.com | sudo sh; then
        echo "[WARN] get.docker.com muvaffaqiyatsiz; apt docker.io ga o'tilmoqda..."
        sudo apt-get update
        sudo apt-get install -y docker.io docker-compose-v2 || sudo apt-get install -y docker.io docker-compose
    fi
else
    echo "[OK] Docker allaqachon o'rnatilgan: $(docker --version)"
fi

sudo systemctl enable --now docker

if docker compose version >/dev/null 2>&1; then
    COMPOSE_CMD="docker compose"
elif command -v docker-compose >/dev/null 2>&1; then
    COMPOSE_CMD="docker-compose"
else
    echo "[INFO] Docker Compose plugin o'rnatilmoqda..."
    sudo apt-get update
    sudo apt-get install -y docker-compose-plugin || sudo apt-get install -y docker-compose-v2 || sudo apt-get install -y docker-compose
    if docker compose version >/dev/null 2>&1; then
        COMPOSE_CMD="docker compose"
    else
        COMPOSE_CMD="docker-compose"
    fi
fi
echo "[OK] Compose tayyor: $COMPOSE_CMD"

TARGET_USER="${SUDO_USER:-$USER}"
echo "[INFO] '$TARGET_USER' foydalanuvchisini 'docker', 'dialout', 'video' guruhlariga qo'shilmoqda..."
sudo usermod -aG docker "$TARGET_USER" || true
sudo usermod -aG dialout "$TARGET_USER" || true
sudo usermod -aG video "$TARGET_USER" || true

UDEV_RULE_FILE="/etc/udev/rules.d/99-ldlidar.rules"
echo "[INFO] LD19, Arduino Uno va HP60C uchun udev qoidalari yozilmoqda..."
sudo tee "$UDEV_RULE_FILE" >/dev/null <<'EOF'
# LDRobot LD19 (CP2102 USB-UART)
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", SYMLINK+="ldlidar"
# CH340 USB-UART muqobil adapteri uchun
KERNEL=="ttyUSB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE:="0666", SYMLINK+="ldlidar"
# Arduino Uno R3 (ATmega16U2)
KERNEL=="ttyACM*", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0043", MODE:="0666", SYMLINK+="arduino_uno"
KERNEL=="ttyACM*", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0001", MODE:="0666", SYMLINK+="arduino_uno"
# Angstrong Nuwa-HP60C (UVC 3D RGB-D camera)
SUBSYSTEM=="usb", ATTR{idVendor}=="3482", ATTR{idProduct}=="6723", MODE:="0666", GROUP="video"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger

DOCKER_BIN="$(command -v docker)"
SERVICE_FILE="/etc/systemd/system/amr-robot.service"
echo "[INFO] Avtomatik ishga tushuvchi systemd xizmati yaratilmoqda: $SERVICE_FILE"
if [ "$COMPOSE_CMD" = "docker compose" ]; then
    EXEC_START="${DOCKER_BIN} compose -f ${REPO_ROOT}/docker/docker-compose.yml up -d"
    EXEC_STOP="${DOCKER_BIN} compose -f ${REPO_ROOT}/docker/docker-compose.yml down"
else
    DC_BIN="$(command -v docker-compose)"
    EXEC_START="${DC_BIN} -f ${REPO_ROOT}/docker/docker-compose.yml up -d"
    EXEC_STOP="${DC_BIN} -f ${REPO_ROOT}/docker/docker-compose.yml down"
fi

sudo tee "$SERVICE_FILE" >/dev/null <<EOF
[Unit]
Description=AMR Robot ROS 2 SLAM + Web Control Portal
After=network-online.target docker.service
Wants=network-online.target
Requires=docker.service

[Service]
Type=oneshot
RemainAfterExit=yes
WorkingDirectory=${REPO_ROOT}
ExecStart=${EXEC_START}
ExecStop=${EXEC_STOP}
TimeoutStartSec=180

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable amr-robot.service

echo ""
echo "=== Sozlash tugadi! ==="
echo "systemd holati: $(systemctl is-enabled amr-robot.service)"
echo "Keyingi qadam: obrazni yig'ish va ishga tushirish:"
echo "  cd ${REPO_ROOT} && sudo ${COMPOSE_CMD} -f docker/docker-compose.yml build && sudo systemctl start amr-robot.service"
