cd /home/jetson/Desktop/shaobing/26Navigation
source ~/.bashrc
source install/setup.bash
nohup ros2 launch rm_nav_bringup bringup_real.launch.py \
world:=329 \
mode:=nav \
lio:=fastlio \
localization:=slam_toolbox \
lio_rviz:=False \
nav_rviz:=False > real_nav.log 2>&1 &