#!/bin/bash
# Dec 14, 26
# rp_run.sh 
# run: ./rp_run.sh
# desc: runs without building from root@a/ros2_ws
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 launch my_lidar_processor green_robot.launch.py

