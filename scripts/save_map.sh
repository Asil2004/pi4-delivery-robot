#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
COMPOSE_FILE="$REPO_ROOT/docker/docker-compose.yml"

MAP_NAME="${1:-map_$(date +%Y%m%d_%H%M%S)}"

echo "[INFO] Xarita saqlanmoqda: /maps/${MAP_NAME} ..."
docker compose -f "$COMPOSE_FILE" exec -T ld19_slam \
    bash -c "source /opt/ros/humble/setup.bash && ros2 run nav2_map_server map_saver_cli -f /maps/${MAP_NAME}"

PGM_FILE="$REPO_ROOT/maps/${MAP_NAME}.pgm"
YAML_FILE="$REPO_ROOT/maps/${MAP_NAME}.yaml"

if [ -f "$PGM_FILE" ] && [ -f "$YAML_FILE" ]; then
    echo "[OK] Xarita muvaffaqiyatli saqlandi:"
    ls -lh "$PGM_FILE" "$YAML_FILE"
else
    echo "[XATO] Xarita fayllari topilmadi: $PGM_FILE / $YAML_FILE"
    exit 1
fi
