cmake_minimum_required(VERSION 3.0.2)
project(dev_common)


find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES dev_common
 CATKIN_DEPENDS roscpp rospy
 # DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/dev_common.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)
