#!/bin/bash
# Dec 14, 26
# d1t2_listener.sh
# run: ./d1t2_listener.sh
# desc: runs cpp_pubsub listener piece in term 2. cpp_pubsub talker must be running already
#
docker exec -it ros2_sb1 bash -c "source /opt/ros/jazzy/setup.bash && source /root/ros2_sbws/install/setup.bash && ros2 run cpp_pubsub listener"
