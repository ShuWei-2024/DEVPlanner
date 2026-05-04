cmake_minimum_required(VERSION 3.0.2)
project(planner)

set(CMAKE_CXX_FLAGS "-std=c++17 ${CMAKE_CXX_FLAGS} -O3 -Wall")

find_package(catkin REQUIRED COMPONENTS
  map_manager
  nav_msgs
  octomap_ros
  onboard_detector
  roslib
  roscpp
  rospy
  std_msgs
  traj_utils
  dev_common
  mockamap
)

find_package(Eigen3 REQUIRED)

set(DEVDIFFUSION_TRT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/deploy_tensorrt)
add_subdirectory(${DEVDIFFUSION_TRT_DIR} ${CMAKE_CURRENT_BINARY_DIR}/devdiffusion_trt)

catkin_package()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(dev_planner_node 
              src/dev_planner_node.cpp
              src/planner_manager.cpp
              src/global_planner.cpp
              src/local_planner.cpp)

target_link_libraries(dev_planner_node
  ${catkin_LIBRARIES}
  devdiffusion_trt
)
