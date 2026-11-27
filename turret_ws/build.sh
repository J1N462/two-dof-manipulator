#!/usr/bin/env bash
# turret_ws 빌드.  ./build.sh  [colcon build 옵션, 예: --packages-select turret_bringup]
#
# 왜 스크립트인가: PATH에 ~/.local/bin/python3.10(uv 등)이 /usr/bin보다 먼저 있으면 CMake가 그 파이썬을 잡아
# ament가 catkin_pkg를 못 찾고 빌드가 실패한다. ROS 2 Jazzy는 시스템 파이썬(3.12)을 써야 하므로 여기서 고정한다.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
set +u
source /opt/ros/jazzy/setup.bash
set -u
colcon build "$@" --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
