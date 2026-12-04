#!/usr/bin/env zsh
set -e
source "${0:A:h}/robot_env.zsh"
cd "$X2_GRASP_WS"
exec ros2 launch x2_grasp grasp_then_navigate_301.launch.py "$@"
