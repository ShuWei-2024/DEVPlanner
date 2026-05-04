#!/bin/bash
PROJ_DIR=$(cd $(dirname ${BASH_SOURCE[0]}); cd ..; pwd)
conda activate uav

TENSORRT_ROOT=${TENSORRT_ROOT:-/home/cyanluo/mnt/software/linux_software/TensorRT-8.6.1.6}
if [ -d "$TENSORRT_ROOT/lib" ]; then
  export LD_LIBRARY_PATH=$TENSORRT_ROOT/lib:$LD_LIBRARY_PATH
fi

source $PROJ_DIR/devel/setup.bash
