#!/usr/bin/env bash
# Optional environment helper for the single standard Humble workspace.
# ROS setup scripts read optional unset variables.
set -eo pipefail
example_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace="$example_root/ros2_ws"
command=${1:-help}
if [[ $# -gt 0 ]]; then shift; fi
if [[ "$command" == help || "$command" == --help || "$command" == -h ]]; then
    cat <<'USAGE'
Usage: bash example/ros2_humble.bash COMMAND [ARGS...]
  build [colcon options]  Verify grasp source, then run one colcon build
  shell                   Load Humble and this workspace, then open a shell
  exec COMMAND ...        Run a command in that environment
  sim [launch options]    Start the full delivery services
  check                   Show the workspace and installed package locations
Run in an environment with ROS 2 Humble installed, such as Ubuntu 22.04 / WSL.
USAGE
    exit 0
fi
[[ -r /opt/ros/humble/setup.bash ]] || { echo 'ROS 2 Humble is required.' >&2; exit 1; }
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH PYTHONHOME
unset LD_LIBRARY_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION VIRTUAL_ENV
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_SHLVL BASH_ENV ENV LOCPATH COLCON_LOG_PATH
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export LANG=C.UTF-8 LC_ALL=C.UTF-8 PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source "$example_root/setup.bash"
cd "$workspace"
if [[ "$command" == build ]]; then
    python3 verify_source.py
    export MAKEFLAGS="${MAKEFLAGS:--j2}"
    exec colcon build "$@"
fi
if [[ -r install/local_setup.bash ]]; then
    source install/local_setup.bash
fi
case "$command" in
    shell) exec /usr/bin/bash --noprofile --norc ;;
    exec) [[ $# -gt 0 ]] || { echo 'exec requires a command.' >&2; exit 2; }; exec "$@" ;;
    sim)
        export ROS_DOMAIN_ID=${X02_SIM_DOMAIN_ID:-70}
        exec ros2 launch eldercare_delivery services.launch.py "$@" ;;
    check)
        printf 'workspace=%s\nROS_DISTRO=%s\n' "$workspace" "$ROS_DISTRO"
        for package in aimdk_msgs x2_grasp eldercare_delivery; do
            ros2 pkg prefix "$package"
        done ;;
    *) echo "Unknown command: $command" >&2; exit 2 ;;
esac
