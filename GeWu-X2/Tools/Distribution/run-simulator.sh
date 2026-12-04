#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
mkdir -p Logs
exec ./X02ElderCareSimulator "$@" \
    --x2-portable-grasp --grasp-bench --disable-bootstrap \
    --ros-ip 127.0.0.1 --ros-port 7447 --sim-speed 1 \
    --rgbd-hd --no-compressed-rgb --free-base --control-render-60hz \
    -popupwindow -screen-fullscreen 0 \
    -logFile "$PWD/Logs/Player.log"
