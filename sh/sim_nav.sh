export PYTHONPATH="/home/jetson/Documents/NeuPAN:$PYTHONPATH"
export NEUPAN_PYTHON_LIB="/usr/lib/aarch64-linux-gnu/libpython3.10.so"
export LD_PRELOAD="/usr/lib/aarch64-linux-gnu/libpython3.10.so${LD_PRELOAD:+:$LD_PRELOAD}"

source install/setup.bash
ros2 launch rm_nav_bringup bringup_sim.launch.py \
world:=RMUL \
mode:=nav \
lio:=fastlio \
localization:=slam_toolbox \
lio_rviz:=False \
nav_rviz:=True