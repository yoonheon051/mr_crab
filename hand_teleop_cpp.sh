#!/bin/bash
# 손 따라 움직이기(카메라 고정, 제어는 C++ 노드 hand_teleop_controller, 팔꿈치 특이점 한계 포함). bringup이 켜진 상태에서 실행.
# 인자는 hand_teleop.py 로 그대로 간다 (예: --dry-run, --topic). C++ 노드 매개변수는 OMX_CTRL_ARGS 로 준다:
#   OMX_CTRL_ARGS="-p z_range:=0.1 -p pan_sign:=1.0" ./hand_teleop_cpp.sh
# 처음 한 번은 ./build_cpp.sh 로 빌드.
source "$(dirname "$0")/_cpp_ctrl.sh" hand_teleop_controller hand_teleop.py "$@"
