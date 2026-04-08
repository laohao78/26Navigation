#!/bin/bash
bash ~/sh/kill.sh
bash ~/sh/kill.sh

set -eo pipefail

echo "=== bringup start ==="

# 1) Serial bringup
cd /home/jetson/Desktop/shaobing/26Navigation
if compgen -G "/dev/ttyACM*" > /dev/null; then
  sudo chmod 666 /dev/ttyACM*
else
  echo "[warn] /dev/ttyACM* not found, skip chmod"
fi
source install/setup.bash
nohup ros2 launch rm_serial_driver rm_serial_driver.launch.py > ~/Desktop/Serial_bringup.log 2>&1 &
echo "[ok] serial started"

sleep 1

# 2) Real navigation bringup
cd /home/jetson/Desktop/shaobing/26Navigation
source ~/.bashrc
source install/setup.bash
nohup ros2 launch rm_nav_bringup bringup_real.launch.py \
world:=RMUL2026H \
mode:=nav \
lio:=fastlio \
localization:=slam_toolbox \
lio_rviz:=False \
nav_rviz:=True > ~/Desktop/real_nav.log 2>&1 &
echo "[ok] navigation started"

sleep 1

# 3) Decision bringup
cd /home/jetson/Desktop/shaobing/26Decision
source ./install/setup.bash
nohup ros2 launch rm_behavior_tree rm_behavior_tree.launch.py style:=v1.xml use_sim_time:=False > ~/Desktop/behavior_tree.log 2>&1 &
echo "[ok] decision started"   

sleep 1

# 4) AutoAim bringup
cd /home/jetson/Desktop/shaobing/26AutoAim
nohup ./build/WHUTRM2026 > ~/Desktop/auto_aim.log 2>&1 &
echo "[ok] autoaim started"

echo "=== bringup done ==="
