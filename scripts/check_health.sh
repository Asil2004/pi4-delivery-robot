#!/bin/bash
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
COMPOSE_FILE="$REPO_ROOT/docker/docker-compose.yml"

echo "=== 1. LD19 Serial Qurilma Tekshiruvi ==="
ls -l /dev/ldlidar /dev/ttyUSB* 2>/dev/null || echo "[OGOHLANTIRISH] /dev/ldlidar yoki /dev/ttyUSB* topilmadi! USB kabelni tekshiring."

echo ""
echo "=== 2. Docker Konteyner Holati ==="
if ! docker compose -f "$COMPOSE_FILE" ps --status running | grep -q "ld19_slam"; then
    echo "[XATO] 'ld19_slam' konteyneri ishlamayapti. Ishga tushirish: docker compose -f docker/docker-compose.yml up -d"
    exit 1
fi
docker compose -f "$COMPOSE_FILE" ps

echo ""
echo "=== 3. Faol ROS 2 Tugunlari ==="
docker compose -f "$COMPOSE_FILE" exec -T ld19_slam \
    bash -c "source /opt/ros/humble/setup.bash && source /opt/ldlidar_ws/install/setup.bash && source /ros2_ws/install/setup.bash && ros2 node list"

echo ""
echo "=== 4. Topic Chastotalari (/scan va /odom, 6 soniyalik tekshiruv) ==="
docker compose -f "$COMPOSE_FILE" exec -T ld19_slam \
    bash -c "source /opt/ros/humble/setup.bash && timeout 6s ros2 topic hz /scan --window 15 || true"
docker compose -f "$COMPOSE_FILE" exec -T ld19_slam \
    bash -c "source /opt/ros/humble/setup.bash && timeout 6s ros2 topic hz /odom --window 15 || true"

echo ""
echo "=== 5. TF Zanjiri Tekshiruvi (map -> odom -> base_link -> base_laser) ==="
docker compose -f "$COMPOSE_FILE" exec -T ld19_slam \
    bash -c "source /opt/ros/humble/setup.bash && timeout 5s ros2 run tf2_ros tf2_echo map base_laser 2>/dev/null | head -n 10 || true"
