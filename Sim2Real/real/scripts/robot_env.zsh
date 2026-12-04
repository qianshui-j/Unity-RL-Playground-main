export X2_GRASP_WS=${X2_GRASP_WS:-${${(%):-%N}:A:h:h}}
export X2_ROS_ROOT=${X2_ROS_ROOT:-/opt/ros/humble}
export X2_AIMDK_WS=${X2_AIMDK_WS:-${HOME}/aimdk}

for setup_file in "$X2_ROS_ROOT/setup.zsh" "$HOME/.aima/env/bashrc" \
                  "$X2_AIMDK_WS/install/setup.zsh" "$X2_GRASP_WS/install/setup.zsh"; do
  if [[ ! -r "$setup_file" ]]; then
    print -u2 -- "Missing robot environment: $setup_file"
    return 1
  fi
done

source "$X2_ROS_ROOT/setup.zsh" || return 1
source <(sed '/setup\.bash/d' "$HOME/.aima/env/bashrc") || return 1
source "$X2_AIMDK_WS/install/setup.zsh" || return 1
source "$X2_GRASP_WS/install/setup.zsh" || return 1
