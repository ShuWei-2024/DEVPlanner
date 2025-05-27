#!/bin/bash
SCRIPT_DIR=$(cd $(dirname ${BASH_SOURCE[0]}); pwd)
source $SCRIPT_DIR/env_isaac.sh
roslaunch planner dynamic_navigation_isaac_rviz.launch > /dev/null 2>&1 &
roslaunch planner devplanner_isaac.launch