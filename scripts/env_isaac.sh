#!/bin/bash
PROJ_DIR=$(cd $(dirname ${BASH_SOURCE[0]}); cd ..; pwd)
conda activate uav
source $PROJ_DIR/devel/setup.bash
