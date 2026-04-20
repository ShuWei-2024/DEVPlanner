cmake_minimum_required(VERSION 3.0.2)
project(traj_tracker)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp)
find_package(osqp REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  quadrotor_msgs
  roscpp
  rospy
  std_msgs
  traj_utils
  roslib
  message_generation
)

add_message_files(
  FILES
  posCtrlDebug.msg
  )

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES traj_tracker
 CATKIN_DEPENDS geometry_msgs quadrotor_msgs roscpp rospy std_msgs traj_utils message_runtime
#  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  SYSTEM
  ${EIGEN3_INCLUDE_DIR}
  ${YAML_CPP_INCLUDE_DIR}
)

file(GLOB_RECURSE SOURCES "src/*.*")

add_executable(traj_tracker ${SOURCES})
add_dependencies(traj_tracker ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(traj_tracker 
    ${catkin_LIBRARIES} 
    yaml-cpp
    osqp::osqp
)