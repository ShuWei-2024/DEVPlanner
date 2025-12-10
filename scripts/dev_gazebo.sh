#!/bin/bash
SCRIPT_DIR=$(cd $(dirname ${BASH_SOURCE[0]}); pwd)
source "$SCRIPT_DIR/env_gazebo.sh"

# 记录后台进程 PID 的数组
pids=()

cleanup() {
  echo "🧹 Cleaning up background processes..."

  for pid in "${pids[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then   # 先检查还在不在
      echo "  killing $pid"
      kill "$pid" 2>/dev/null || true
    fi
  done

  # 专门处理 gazebo
  echo "🧹 Cleaning Gazebo (gzserver/gzclient)..."

  rosnode kill /gazebo      2>/dev/null || true
  rosnode kill /gazebo_gui  2>/dev/null || true

  pkill -f gzserver 2>/dev/null || true
  pkill -f gzclient 2>/dev/null || true

  # 等真正退出
  wait
}

# 收到 Ctrl+C (INT) 或 kill 命令 (TERM)，或脚本正常退出时，都执行 cleanup
trap cleanup INT TERM EXIT

roslaunch planner devplanner_gazebo.launch &
pids+=($!)
sleep 5

rosservice call /mavros/set_stream_rate '{stream_id: 0, message_rate: 100, on_off: true}'
# 提高 IMU 原始数据 /mavros/imu/data_raw（HIGHRES_IMU, msg id=105）到约 100Hz
rosrun mavros mavcmd long 511 105 10000 0 0 0 0 0
# 提高 IMU 计算后数据 /mavros/imu/data（ATTITUDE_QUATERNION, msg id=31）到约 100Hz
rosrun mavros mavcmd long 511 31 10000 0 0 0 0 0
# 提高本地位置 LOCAL_POSITION_NED（msg id=32），影响 /mavros/local_position/*（含 odom）到约 100Hz
rosrun mavros mavcmd long 511 32 10000 0 0 0 0 0
# 如果你的固件用 ODOMETRY（msg id=331）来驱动 /mavros/local_position/odom，也把它拉到约 100Hz
rosrun mavros mavcmd long 511 331 10000 0 0 0 0 0

roslaunch px4ctrl run_node.launch &
pids+=($!)

sleep 3

rosrun rqt_reconfigure rqt_reconfigure &
pids+=($!)
rostopic pub -1  takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 1"

# 等所有后台程序（roslaunch / rqt）退出，期间 Ctrl+C 会触发 cleanup
wait
