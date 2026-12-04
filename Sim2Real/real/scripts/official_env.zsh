# Source from zsh. Use local_setup to avoid colcon's historical underlay chains.
export X2_GRASP_WS=${X2_GRASP_WS:-${${(%):-%N}:A:h:h}}
export X2_ROS_ROOT=${X2_ROS_ROOT:-/opt/ros/humble}
export X2_AIMDK_WS=${X2_AIMDK_WS:-$HOME/aimdk}
function _x2_official_environment() {
  local env_name entry
  local -a kept
  # Remove any previously sourced custom navigation overlay (both symlink paths).
  for env_name in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH PATH; do
    kept=()
    for entry in ${(s.:.)${(P)env_name}}; do
      case "$entry" in
        *agibot-x2-navigation*|*/agibot_tour|*/agibot_tour/*|*/my_nav2_pointcloud_pkg|*/my_nav2_pointcloud_pkg/*) ;;
        *) kept+=("$entry") ;;
      esac
    done
    export "$env_name=${(j.:.)kept}"
  done
  unset X2_NAV_WS
  source "$X2_ROS_ROOT/setup.zsh" || return 1
  source <(sed '/setup\.bash/d' "$HOME/.aima/env/bashrc") || return 1
  source "$X2_AIMDK_WS/install/local_setup.zsh" || return 1
  source "$X2_GRASP_WS/install/local_setup.zsh" || return 1
  python3 "$X2_GRASP_WS/scripts/official_dds.py" \
    "$HOME/.aima/env/ros_dds_configuration.xml" "/tmp/x2_official_dds_${UID}.xml" || return 1
  export FASTRTPS_DEFAULT_PROFILES_FILE="/tmp/x2_official_dds_${UID}.xml"
  export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
  export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
}
_x2_official_environment
_x2_official_result=$?
unfunction _x2_official_environment
return $_x2_official_result
