#!/usr/bin/env bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
source /opt/ros/jazzy/setup.bash
export GZ_IP=127.0.0.1 GZ_PARTITION=rokey_rc_visual_v2_$USER ROS_DOMAIN_ID=93
export PYTHONDONTWRITEBYTECODE=1 YOLO_CONFIG_DIR="$PWD/data/yolo"
export GZ_SIM_RESOURCE_PATH="$PWD:$HOME/rokey_ws/gazebo/rokey_lab"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
mkdir -p data
case "$1" in
  world) python3 bench/world.py "$2"; exec gz sim -r -s --headless-rendering -v 2 data/"$2".sdf ;;
  capture) shift; exec /usr/bin/python3 -u bench/capture.py "$@" ;;
  score) shift; exec "$HOME/venvs/rokey_venv/bin/python3" -u bench/score.py "$@" ;;
  show) python3 bench/world.py new; exec gz sim -r data/new.sdf ;;
esac
