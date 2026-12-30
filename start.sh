#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
if [[ ! -f install/local_setup.bash || ! -x install/gemini_camera/lib/gemini_camera/gemini_node ]]; then
  ./tools/prepare_sdk.sh
  colcon build --packages-select gemini_camera --cmake-args -DCMAKE_BUILD_TYPE=Release
fi
source install/local_setup.bash
exec ros2 launch gemini_camera gemini.launch.py "$@"
