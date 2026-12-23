#!/bin/bash
# Dec 14, 26
# d1start_dev.sh
# run: ./d1start_dev.sh
# desc: starts ros2_sb1 for Non production mirror development and testing
#
docker stop ros2_jazzy 2>/dev/null
docker stop ros2_sb 2>/dev/null
docker rm -f ros2_sb1 2>/dev/null
docker run -it --name ros2_sb1 \
  --network=host \
  -v /home/jd/ros2_sbws:/root/ros2_sbws \
  -w /root/ros2_sbws \
  ros2_jazzy_ready \
  bash -c "source /opt/ros/jazzy/setup.bash && [ -f /root/ros2_sbws/install/setup.bash ] && source /root/ros2_sbws/install/setup.bash; exec bash"
