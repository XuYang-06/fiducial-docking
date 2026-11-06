#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
command -v ros2 >/dev/null || { echo "请先 source /opt/ros/<发行版>/setup.bash" >&2; exit 1; }
command -v colcon >/dev/null || { echo "请先安装 colcon" >&2; exit 1; }
cd "$ROOT"
exec colcon build --base-paths src --packages-select aruco_msgs truss_alignment --executor sequential "$@"
