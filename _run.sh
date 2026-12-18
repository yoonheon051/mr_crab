#!/bin/bash
# dialout 그룹이 현재 셸에 아직 적용되지 않았으면 sg로 감싸서 재실행한다. 시뮬레이션(OMX_SIM=1)은 직렬 포트를 안 써서 건너뛴다.
if [ "${OMX_SIM:-0}" != 1 ] && ! id -nG | tr ' ' '\n' | grep -qx dialout; then
  exec sg dialout -c "bash $(printf '%q ' "$0" "$@")"
fi
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"   # 이 저장소 폴더 (부른 스크립트가 써도 됨)
source "$DIR/env.sh"
