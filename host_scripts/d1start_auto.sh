#!/bin/bash
# Dec 14, 26
# d1start_auto.sh
# run: ./d1start_auto.sh
# desc: auto starts production on reboot
#
docker stop ros2_sb 2>/dev/null
docker stop ros2_jazzy 2>dev/null
docker rm -f ros2_sb1 2>/dev/null
docker run -d --name ros2_sb1 \
  --restart unless-stopped \
  -w /root/ros2_sbws \
  ros2_jazzy_ready \
  bash -c "source /opt/ros/jazzy/setup.bash && source /root/ros2_sbws/install/setup.bash; tail -f /dev/null"
echo "Non-mirror sandbox started. Run 'docker logs -f ros2_sb1' to view output."
