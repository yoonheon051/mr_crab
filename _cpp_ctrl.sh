#!/bin/bash
# hand_follow_cpp.sh / hand_teleop_cpp.sh 공통부: C++ 제어 노드를 띄우고 Python 인식 스크립트를 --cpp 로 실행한다.
#   source _cpp_ctrl.sh <C++ 노드 이름> <Python 스크립트> "$@"
# C++ 노드 매개변수는 OMX_CTRL_ARGS 로 받는다.
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
NODE_NAME="$1"
SCRIPT="$2"
shift 2
if ! ros2 pkg prefix mr_crab_control >/dev/null 2>&1; then
  echo "[hand] mr_crab_control 이 빌드되지 않았습니다. 먼저 ./build_cpp.sh 를 실행하세요." >&2
  exit 1
fi
# shellcheck disable=SC2086
ros2 run mr_crab_control "$NODE_NAME" --ros-args ${OMX_CTRL_ARGS} &
NODE=$!
# 노드는 PID로 끈다 (pkill -f 는 자기 셸까지 죽일 수 있음)
trap 'kill -INT $NODE 2>/dev/null; wait $NODE 2>/dev/null' EXIT
python3 "$DIR/$SCRIPT" --cpp "$@"
