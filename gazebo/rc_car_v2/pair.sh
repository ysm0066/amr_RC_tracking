#!/usr/bin/env bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
export LAB_DOMAIN=94 LAB_PARTITION=rokey_rc_pair_v2_$USER LAB_MODE=headless
export ROS_LOG_DIR="$PWD/data/roslogs" PYTHONDONTWRITEBYTECODE=1 YOLO_CONFIG_DIR="$PWD/data/yolo"
source bench/tb4/env.sh
export GZ_SIM_RESOURCE_PATH="$PWD:$HOME/rokey_ws/gazebo/rokey_lab"
mkdir -p data/sync
case "$1" in
  start) python3 bench/tb4/world_pair.py; exec ros2 launch "$PWD/bench/tb4/pair.launch.py" ;;
  capture) exec "$HOME/venvs/rokey_venv/bin/python3" -u bench/tb4/measure.py data/sync undock ;;
esac
