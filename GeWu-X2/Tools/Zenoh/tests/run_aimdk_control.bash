#!/usr/bin/env bash
# Only Humble and the interface package are exposed to this client.
set -eo pipefail
repository=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd)
source "$repository/example/setup.bash"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH PYTHONHOME
unset LD_LIBRARY_PATH VIRTUAL_ENV CONDA_PREFIX CONDA_DEFAULT_ENV
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source "$repository/example/ros2_ws/install/aimdk_msgs/share/aimdk_msgs/local_setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0
exec /usr/bin/python3 "$repository/unity/Tools/Zenoh/tests/aimdk_control_probe.py" "$@"
