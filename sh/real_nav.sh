source install/setup.bash
ros2 launch rm_nav_bringup bringup_real.launch.py \
world:=0402 \
mode:=nav \
lio:=fastlio \
localization:=slam_toolbox \
lio_rviz:=False \
nav_rviz:=True 2>&1 | tee 0330log