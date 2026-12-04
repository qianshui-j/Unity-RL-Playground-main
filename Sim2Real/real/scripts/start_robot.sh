#!/usr/bin/env bash
set -e
source /home/agi/x2_grasp_ws-test/scripts/robot_env.bash
exec ros2 launch x2_grasp unified_grasp.launch.py \
  mode:=grounding ik_backend:=native execute:=false "$@"
