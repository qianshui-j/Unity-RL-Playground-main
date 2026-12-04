#!/usr/bin/env zsh
# Run inside the local Humble distrobox. Only starts RViz, never Nav2.
set -e
# This is a standalone viewer: avoid inherited Jazzy/workspace overlays.
unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
unset COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.zsh
export ROS_LOG_DIR=/tmp/x2_fetch_rviz_${UID}/log
export XDG_CACHE_HOME=/tmp/x2_fetch_rviz_${UID}/cache
mkdir -p "$ROS_LOG_DIR" "$XDG_CACHE_HOME"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/x2_fetch_rviz_fastdds_${UID}.xml
export FASTDDS_DEFAULT_PROFILES_FILE=$FASTRTPS_DEFAULT_PROFILES_FILE
python3 - "${X2_ROBOT_IP:-192.168.1.246}" "$FASTRTPS_DEFAULT_PROFILES_FILE" <<'PY'
import ipaddress
import socket
import sys
from pathlib import Path
robot = str(ipaddress.IPv4Address(sys.argv[1]))
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
    probe.connect((robot, 7400))
    local = probe.getsockname()[0]
Path(sys.argv[2]).write_text(f'''<?xml version="1.0" encoding="UTF-8"?>
<dds><profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>fetch_wifi</transport_id><type>UDPv4</type>
      <maxInitialPeersRange>64</maxInitialPeersRange>
      <interfaceWhiteList><address>{local}</address></interfaceWhiteList>
    </transport_descriptor>
    <transport_descriptor><transport_id>fetch_shm</transport_id><type>SHM</type>
      <segment_size>33554432</segment_size><port_queue_capacity>1024</port_queue_capacity>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="fetch_rviz" is_default_profile="true"><rtps>
    <useBuiltinTransports>false</useBuiltinTransports>
    <userTransports><transport_id>fetch_shm</transport_id><transport_id>fetch_wifi</transport_id></userTransports>
    <builtin><initialPeersList><locator><udpv4><address>{robot}</address></udpv4></locator></initialPeersList></builtin>
  </rtps></participant>
</profiles></dds>
''', encoding='utf-8')
print(f'RViz DDS: local={local}, robot={robot}, domain=0', flush=True)
PY
exec rviz2 -d "${X2_RVIZ_CONFIG:-${0:A:h:h}/src/x2_fetch/config/navigation_view.rviz}" "$@"
