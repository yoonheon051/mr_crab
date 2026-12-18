#!/bin/bash
# 로봇 없이 시뮬레이션으로 bringup: 가짜 하드웨어(ros2_control mock, 물리 없음) + RViz + 대시보드.
# 컨트롤러·토픽·액션 이름이 실물과 같아서 dance / go_home / music_dance / 대시보드 / hand_teleop 을 그대로 돌릴 수 있다.
# 켜지면 실물처럼 bringup 자세([0, -1, 1, 0])로 가고, Ctrl+C(또는 ./stop.sh)를 누르면 홈 자세로 간 뒤 끝난다.
#
#   ./sim.sh                       # RViz + 대시보드
#   OMX_RVIZ=0 ./sim.sh            # RViz 없이
#   OMX_CAM=/dev/video0 ./sim.sh   # 웹캠도 (hand_teleop 시험)
#   그 밖의 인자는 ros2 launch 로 그대로 간다 (예: init_position:=false)
OMX_SIM=1 exec "$(dirname "$0")/bringup.sh" "$@"
