#!/bin/bash
SCRIPT_DIR=$(cd $(dirname ${BASH_SOURCE[0]}); pwd)
source $SCRIPT_DIR/env_isaac.sh
# roslaunch mavros apm.launch fcu_url:=udp://:14552@ &
roslaunch mavros apm.launch fcu_url:=tcp://:5762@ &
roslaunch planner dynamic_navigation_isaac_rviz.launch > /dev/null 2>&1 &
roslaunch planner devplanner_isaac.launch & sleep 5
rosservice call /mavros/set_message_interval "{message_id: 27, message_rate: 200.0}"
rosservice call /mavros/set_message_interval "{message_id: 31, message_rate: 200.0}"
rosservice call /mavros/set_message_interval "{message_id: 32, message_rate: 100.0}"
roslaunch px4ctrl run_node_coax.launch & sleep 10;
# rosrun rqt_reconfigure rqt_reconfigure & sleep 5;
rostopic pub -1  takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 1"