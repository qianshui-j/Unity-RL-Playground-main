#!/usr/bin/env zsh
set -e
export X2_GRASP_WS=${X2_GRASP_WS:-${0:A:h:h}}
export X2_NAV_WS=${X2_NAV_WS:-$HOME/agibot-x2-navigation}
source "$X2_GRASP_WS/scripts/fetch_nav2_env.zsh"
cd "$X2_GRASP_WS"
exec ros2 launch x2_fetch fetch_water.launch.py navigation_workspace:="$X2_NAV_WS" "$@"
