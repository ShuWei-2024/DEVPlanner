cmake_minimum_required(VERSION 3.0.2)
project(traj_tracker)

find_package(Eigen3 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  quadrotor_msgs
  roscpp
  rospy
  std_msgs
  traj_utils
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES traj_tracker
 CATKIN_DEPENDS geometry_msgs quadrotor_msgs roscpp rospy std_msgs traj_utils
#  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  SYSTEM
  ${EIGEN3_INCLUDE_DIR}
)

add_executable(traj_tracker src/traj_tracker.cpp src/traj_tracker_node.cpp)
target_link_libraries(traj_tracker ${catkin_LIBRARIES})