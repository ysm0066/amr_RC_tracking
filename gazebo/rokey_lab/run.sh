#!/usr/bin/env bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
source ./env.sh
export GZ_SIM_RESOURCE_PATH="$PWD:$GZ_SIM_RESOURCE_PATH"
if [[ -e /dev/nvidia0 && -z "${LAB_CPU:-}" ]]; then export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia; fi
default_view=course
if [[ ${1:-} == nav ]]; then default_view=close; fi
view="${LAB_VIEW:-$default_view}"
case "$view" in course|close|map) ;; *) echo 'LAB_VIEW = course | close | map';exit 1;; esac
export LAB_GUI="$PWD/$view.config"
case "${1:-robot}" in
  drive) shift; exec /usr/bin/python3 "$PWD/drive.py" "$@" ;;
  world) exec gz sim -r -v 2 --gui-config "$LAB_GUI" "$PWD/rokey_lab.sdf" ;;
  server) exec gz sim -r -s --headless-rendering -v 2 "$PWD/rokey_lab.sdf" ;;
  robot|headless|rviz|nav|nav-headless) export LAB_MODE="${1:-robot}"; if [[ $# -gt 0 ]]; then shift; fi; exec ros2 launch "$PWD/lab.launch.py" "$@" ;;
  *) echo 'bash run.sh [robot|world|server|headless|rviz|nav|nav-headless|drive]'; exit 1 ;;
esac
