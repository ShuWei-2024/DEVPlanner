#!/bin/bash
cd $(dirname ${BASH_SOURCE[0]}); cd ..
catkin_make -DCMAKE_EXPORT_COMPILE_COMMANDS=YES