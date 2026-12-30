#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORKSPACE="$PROJECT_ROOT/ros2_ws"

if [[ ! -f "$WORKSPACE/install/setup.bash" ]]; then
  echo "ROS workspace is not built yet. Run: cd '$WORKSPACE' && colcon build --symlink-install" >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$WORKSPACE/install/setup.bash"

(
  for _ in {1..60}; do
    if curl --fail --silent http://127.0.0.1:8080/ >/dev/null; then
      xdg-open http://127.0.0.1:8080/ >/dev/null 2>&1 || true
      exit 0
    fi
    sleep 1
  done
) >/dev/null 2>&1 &

exec ros2 launch research_bringup mountain_forest.launch.py "$@"
