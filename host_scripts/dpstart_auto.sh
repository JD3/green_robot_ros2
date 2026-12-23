#!/bin/bash
# Dec 14, 26
# dpstart_auto.sh
# run: ./dpstart_auto.sh
# desc: auto starts production on reboot
#
docker stop ros2_sb1 2>/dev/null
docker stop ros2_sb 2>/dev/null
docker rm -f ros2_jazzy 2>/dev/null
docker run -d --name ros2_jazzy \
  --restart unless-stopped \
  --network=host \
  --device=/dev/ldlidar:/dev/ldlidar \
  --device=/dev/serial0:/dev/serial0 \
  -v /home/jd/ros2_ws:/root/ros2_ws \
  -w /root/ros2_ws \
  ros2_jazzy_ready \
  bash -c "source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 launch my_lidar_processor green_robot.launch.py"
echo "Green Robot ROS 2 nodes started in background. Run 'docker logs -f ros2_jazzy' to view output."
