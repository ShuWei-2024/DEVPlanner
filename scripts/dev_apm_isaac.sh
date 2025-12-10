#!/bin/bash
SCRIPT_DIR=$(cd $(dirname ${BASH_SOURCE[0]}); pwd)
source "$SCRIPT_DIR/env_isaac.sh"

# 记录所有后台进程 PID
pids=()

cleanup() {
  echo "🧹 Cleaning up background processes..."

  for pid in "${pids[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      echo "  killing $pid"
      kill "$pid" 2>/dev/null || true
    fi
  done

  wait
}

# Ctrl+C / TERM / 正常退出时都执行 cleanup
trap cleanup INT TERM EXIT

# ===== 启动各个节点 =====

roslaunch mavros apm.launch fcu_url:=tcp://:5762@ &
pids+=($!)

roslaunch planner dynamic_navigation_isaac_rviz.launch > /dev/null 2>&1 &
pids+=($!)

roslaunch planner devplanner_isaac.launch &
pids+=($!)
sleep 5

rosservice call /mavros/set_message_interval "{message_id: 27, message_rate: 200.0}"
rosservice call /mavros/set_message_interval "{message_id: 31, message_rate: 200.0}"
rosservice call /mavros/set_message_interval "{message_id: 32, message_rate: 100.0}"

roslaunch px4ctrl run_node_coax.launch &
pids+=($!)
sleep 10

rostopic pub -1 takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 1"

# 保持脚本在前台挂着，这样你 Ctrl+C 就能触发 cleanup 杀掉上面这些进程
wait
