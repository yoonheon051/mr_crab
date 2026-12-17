#!/bin/bash
# RC-100 조종기로 팔 움직이기 (C++ 노드 rc100_teleop). bringup이 켜진 상태에서 실행. 처음 한 번은 ./build_cpp.sh 로 빌드.
# 받는 쪽 BT-410 을 USB-시리얼 어댑터(U2D2 UART 포트 등)에 꽂아 두고, 조종기 쪽 BT-410 과 짝을 지어 둔다.
#   ./rc100_teleop.sh                      # /dev/ttyUSB0
#   RC100_PORT=/dev/ttyUSB1 ./rc100_teleop.sh
#   ./rc100_teleop.sh --dry-run            # 팔은 움직이지 않고 버튼 입력만 확인
# 그 밖의 노드 매개변수는 OMX_CTRL_ARGS 로 준다: OMX_CTRL_ARGS="-p yaw_speed:=0.3 -p lin_speed:=0.02" ./rc100_teleop.sh
source "$(dirname "$0")/_run.sh"   # 시리얼 포트를 열려면 dialout 그룹이 필요
DIR="$(cd "$(dirname "$0")" && pwd)"
if ! ros2 pkg prefix mr_crab_control >/dev/null 2>&1; then
  echo "[rc100] mr_crab_control 이 빌드되지 않았습니다. 먼저 ./build_cpp.sh 를 실행하세요." >&2
  exit 1
fi
DRY=false
[[ "${1:-}" == "--dry-run" ]] && DRY=true
PORT="${RC100_PORT:-/dev/ttyUSB0}"
if [[ "$PORT" == "${OMX_PORT:-/dev/ttyACM0}" ]]; then
  echo "[rc100] $PORT 는 로봇팔 포트입니다. RC100_PORT 로 조종기 어댑터 포트를 지정하세요." >&2
  exit 1
fi
# shellcheck disable=SC2086
exec ros2 run mr_crab_control rc100_teleop --ros-args \
  -p device:="$PORT" -p pose_file:="$DIR/ready.json" -p dry_run:=$DRY ${OMX_CTRL_ARGS}
