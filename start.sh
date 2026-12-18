#!/bin/bash
set -e
source /opt/bxi/bxi_ros2_pkg/setup.bash
export AMENT_PREFIX_PATH="/opt/bxi/bxi_rl_controller_ros2_example:/opt/bxi/bxi_rc_slam/install:${AMENT_PREFIX_PATH}"
export ROS_DOMAIN_ID=22
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain Id="any"><General><Interfaces><NetworkInterface name="lo" multicast="true"/></Interfaces><AllowMulticast>true</AllowMulticast></General><Internal><SocketReceiveBufferSize min="64MiB"/></Internal></Domain></CycloneDDS>'
cd "$(dirname "$(readlink -f "$0")")"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
exec .venv/bin/python -m backend.server "$@"
