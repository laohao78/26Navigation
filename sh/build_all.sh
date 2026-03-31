#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash

if [ -f "$HOME/ws_gzsrc/install/setup.bash" ]; then
	source "$HOME/ws_gzsrc/install/setup.bash"
fi

export CMAKE_PREFIX_PATH=/usr/local:${CMAKE_PREFIX_PATH}
export LD_LIBRARY_PATH=/usr/local/lib:${LD_LIBRARY_PATH}

colcon build --symlink-install --parallel-workers 10
# colcon build --symlink-install --parallel-workers 10 --packages-skip ros2_livox_simulation
# colcon build --symlink-install --parallel-workers 4 --packages-select ros2_livox_simulation