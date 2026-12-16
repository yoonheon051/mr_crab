#!/bin/bash
# 손 따라 움직이기(카메라 고정, 제어는 C++ 노드 hand_teleop_controller, 팔꿈치 특이점 한계 포함). bringup이 켜진 상태에서 실행.
# 인자는 hand_teleop.py 로 그대로 간다 (예: --dry-run, --topic). C++ 노드 매개변수는 OMX_CTRL_ARGS 로 준다:
#   OMX_CTRL_ARGS="-p z_range:=0.1 -p pan_sign:=1.0" ./hand_teleop_cpp.sh
# 처음 한 번은 ./build_cpp.sh 로 빌드.
DIR="$(cd "$(dirname "$0")" && pwd)"
source "$DIR/env.sh"
if ! ros2 pkg prefix mr_crab_control >/dev/null 2>&1; then
  echo "[hand] mr_crab_control 이 빌드되지 않았습니다. 먼저 ./build_cpp.sh 를 실행하세요." >&2
  exit 1
fi
# shellcheck disable=SC2086
ros2 run mr_crab_control hand_teleop_controller --ros-args ${OMX_CTRL_ARGS} &
NODE=$!
# 노드는 PID로 끈다 (pkill -f 는 자기 셸까지 죽일 수 있음)
trap 'kill -INT $NODE 2>/dev/null; wait $NODE 2>/dev/null' EXIT
python3 "$DIR/hand_teleop.py" --cpp "$@"
