#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
ROS_WS_SETUP="${ROS_WS_SETUP:-$HOME/ros2_px4_ws/install/setup.bash}"
PYTHON_BIN="${PYTHON_BIN:-/usr/bin/python3}"

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS setup not found: $ROS_SETUP" >&2
  exit 1
fi
if [[ ! -f "$ROS_WS_SETUP" ]]; then
  echo "ROS workspace setup not found: $ROS_WS_SETUP" >&2
  exit 1
fi
if [[ ! -x "$PYTHON_BIN" ]]; then
  echo "Python executable not found: $PYTHON_BIN" >&2
  exit 1
fi

# ROS setup scripts may reference variables that are unset in a fresh shell.
set +u
source "$ROS_SETUP"
source "$ROS_WS_SETUP"
set -u
exec "$PYTHON_BIN" "$PROJECT_ROOT/web/route_server.py"
