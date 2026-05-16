#!/bin/bash
source /opt/ros/noetic/setup.bash
cd $(dirname ${BASH_SOURCE[0]}); cd ..
catkin_make -DCMAKE_EXPORT_COMPILE_COMMANDS=YES -DCMAKE_BUILD_TYPE=Debug -DTENSORRT_ROOT=/home/cyanluo/mnt/software/linux_software/TensorRT-8.6.1.6