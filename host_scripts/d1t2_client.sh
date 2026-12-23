#!/bin/bash
# Dec 14, 26
# d1t2_client.sh
# run: ./d1t2_client.sh
# desc: runs cpp_srvcli client piece in term 2. cpp_srvcli server must be running already
#
docker exec -it ros2_sb1 bash -c "source /opt/ros/jazzy/setup.bash && source /root/ros2_sbws/install/setup.bash && ros2 run cpp_srvcli client 2 3 5"
