#!/bin/bash
# Dec 14, 26
# dpstart_dev.sh
# run: ./dpstart_dev.sh
# desc: starts prod dev without auto start at reboot. stops auto start at reboot. stops ros2_sb and ros2_sb1
#
docker stop ros2_jazzy 2>/dev/null
docker stop ros2_sb 2>/dev/null
docker stop ros2_sb1 2>/dev/null
docker rm -f ros2_jazzy 2>/dev/null
docker run -it --name ros2_jazzy \
  --network=host \
  --device=/dev/ldlidar:/dev/ldlidar \
  --device=/dev/serial0:/dev/serial0 \
  -v /home/jd/ros2_ws:/root/ros2_ws \
  -w /root/ros2_ws \
  ros2_jazzy_ready \
  bash -c "source /opt/ros/jazzy/setup.bash && [ -f /root/ros2_ws/install/setup.bash ] && source /root/ros2_ws/install/setup.bash; exec bash"
