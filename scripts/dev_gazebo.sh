#!/bin/bash
SCRIPT_DIR=$(cd $(dirname ${BASH_SOURCE[0]}); pwd)
source $SCRIPT_DIR/env_gazebo.sh
roslaunch planner devplanner_gazebo.launch & sleep 10;
roslaunch px4ctrl run_node.launch & sleep 5;
rosrun rqt_reconfigure rqt_reconfigure &
rostopic pub -1  takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 1"