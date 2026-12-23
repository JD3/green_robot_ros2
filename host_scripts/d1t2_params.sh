#!/bin/bash
# Dec 14, 26
# d1t2_params.sh
# run: ./d1t2_params.sh
# desc: runs the parameter to be used
#
docker exec -it ros2_sb1 bash -c "source /opt/ros/jazzy/setup.bash && source /root/ros2_sbws/install/setup.bash && ros2 param set /minimal_param_node my_parameter earth"
