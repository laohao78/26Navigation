#!/bin/bash
cd /home/jetson/Desktop/shaobing/26Decision

# Source ROS2 workspace
source ./install/setup.bash

# Launch the behavior tree
nohup ros2 launch rm_behavior_tree rm_behavior_tree.launch.py style:=wit.xml use_sim_time:=False > behavior_tree.log 2>&1 &
