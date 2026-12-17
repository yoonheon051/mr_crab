#!/bin/bash
# 손 따라가기 (제어는 C++ 노드 hand_follow_controller, 팔꿈치 특이점 감속 포함). bringup이 켜진 상태에서 실행.
# 인자는 hand_follow.py 로 그대로 간다 (예: --dry-run). C++ 노드 매개변수는 OMX_CTRL_ARGS 로 준다:
#   OMX_CTRL_ARGS="-p gain:=1.0 -p avoid_elbow:=false" ./hand_follow_cpp.sh
# 처음 한 번은 ./build_cpp.sh 로 빌드.
source "$(dirname "$0")/_cpp_ctrl.sh" hand_follow_controller hand_follow.py "$@"
