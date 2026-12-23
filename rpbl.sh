#!/bin/bash
# Dec 14, 26
# rpbl.sh - [production]
# run from root@a:~/ros2_ws#
# example ./rpbl.sh 1/2/3/a

A="$1"

source /opt/ros/jazzy/setup.bash
cd /root/ros2_ws
if [ "$A" == "1" ]; then
  colcon build --packages-select my_lidar_processor
elif [ "$A" == "2" ]; then
  colcon build --packages-select my_serial_bridge
elif [ "$A" == "3" ]; then
  colcon build --packages-select ldlidar_stl_ros2
elif [ "$A" == "a" ]; then
  colcon build
else
  exit 1
fi
source /root/ros2_ws/install/setup.bash
ros2 launch my_lidar_processor green_robot.launch.py

