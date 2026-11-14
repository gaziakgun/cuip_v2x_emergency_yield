#!/usr/bin/env bash
set -euo pipefail
# Start from one consistent overlay chain, including the real SetStop interface.
set +u
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
source /home/gazi/cuip_carla_ambulance_ws/install/setup.bash
source /home/gazi/cuip_aai_ws/src/v2x_emergency_ws/install/setup.bash
set -u
exec ros2 run cuip_v2x_emergency_yield integration_runner "$@"
