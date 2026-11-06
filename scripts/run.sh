#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
command -v ros2 >/dev/null || { echo "请先 source /opt/ros/<发行版>/setup.bash" >&2; exit 1; }
test -f "$ROOT/install/local_setup.bash" || { echo "请先运行 scripts/build.sh" >&2; exit 1; }
source "$ROOT/install/local_setup.bash"
exec ros2 launch truss_alignment preview.launch.py "config:=${1:-$ROOT/src/truss_alignment/config/truss_alignment.yaml}"
