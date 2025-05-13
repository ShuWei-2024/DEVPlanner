#!/bin/bash
PROJ_DIR=$(cd $(dirname ${BASH_SOURCE[0]}); cd ..; pwd)
conda activate uav
source /opt/ros/noetic/setup.bash
source $PROJ_DIR/devel/setup.bash
source $PROJ_DIR/src/DEVPlanner/uav_simulator/gazeboSetup.bash

source /home/cyanluo/mnt/doc/workPlace/project/LRX/UAV_SIM/ego_planner/PX4-Autopilot/Tools/setup_gazebo.bash /home/cyanluo/mnt/doc/workPlace/project/LRX/UAV_SIM/ego_planner/PX4-Autopilot/ /home/cyanluo/mnt/doc/workPlace/project/LRX/UAV_SIM/ego_planner/PX4-Autopilot/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/cyanluo/mnt/doc/workPlace/project/LRX/UAV_SIM/ego_planner/PX4-Autopilot
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/cyanluo/mnt/doc/workPlace/project/LRX/UAV_SIM/ego_planner/PX4-Autopilot/Tools/sitl_gazebo
