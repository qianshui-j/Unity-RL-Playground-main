#!/usr/bin/env bash
# Load Humble + repository env inside the algorithm container.
set -eo pipefail
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH PYTHONHOME
unset LD_LIBRARY_PATH ROS_VERSION ROS_PYTHON_VERSION VIRTUAL_ENV
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_SHLVL BASH_ENV ENV LOCPATH COLCON_LOG_PATH
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export LANG=C.UTF-8 LC_ALL=C.UTF-8 PYTHONNOUSERSITE=1
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

source /opt/ros/humble/setup.bash

repo_root=${X02_REPOSITORY_ROOT:-}
if [[ -z "$repo_root" || ! -d "$repo_root" ]]; then
    echo "X02_REPOSITORY_ROOT must point at the mounted repository root." >&2
    exit 2
fi
# shellcheck source=/dev/null
source "$repo_root/example/setup.bash"
cd "$repo_root/example/ros2_ws"
if [[ -r install/local_setup.bash ]]; then
    # shellcheck source=/dev/null
    source install/local_setup.bash
fi
exec "$@"
