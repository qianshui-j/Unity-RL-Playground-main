#!/usr/bin/env bash
# Optional shorthand; the workspace also supports colcon build directly.
set -euo pipefail
example_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec bash "$example_root/ros2_humble.bash" build "$@"
