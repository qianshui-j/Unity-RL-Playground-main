# Source from zsh before ros2 launch x2_fetch ... . No nodes are started.
export X2_GRASP_WS=${X2_GRASP_WS:-${${(%):-%N}:A:h:h}}
export X2_NAV_WS=${X2_NAV_WS:-$HOME/agibot-x2-navigation}
source "$X2_GRASP_WS/scripts/robot_env.zsh" || return 1
source "$X2_NAV_WS/tools/deploy_246_environment.zsh" || return 1

# colcon's prepend helper does not move an already present path to the front.
# Remove both copies before reloading the SDK so navigation's old aimdk_msgs
# cannot shadow the SDK's Python messages or shared type-support libraries.
function _x2_fetch_prefer_sdk() {
  local env_name entry
  local -a kept_paths
  for env_name in PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH; do
    kept_paths=()
    for entry in ${(s.:.)${(P)env_name}}; do
      case "$entry" in
        */aimdk_msgs|*/aimdk_msgs/*) ;;
        *) kept_paths+=("$entry") ;;
      esac
    done
    export "$env_name=${(j.:.)kept_paths}"
  done
  source "$X2_AIMDK_WS/install/local_setup.zsh" || return 1
  source "$X2_GRASP_WS/install/local_setup.zsh" || return 1
}
_x2_fetch_prefer_sdk || return 1
unfunction _x2_fetch_prefer_sdk
