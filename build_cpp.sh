#!/bin/bash
# C++ 패키지(cpp/mr_crab_control) 빌드. 결과는 이 폴더의 build/ install/ log/ 에 생기고, env.sh 가 install/ 을 자동으로 source 한다.
# 시험까지: ./build_cpp.sh --test
set -e
cd "$(dirname "$0")"
source ./env.sh
colcon build --base-paths cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
if [ "$1" = "--test" ]; then
  colcon test --base-paths cpp --packages-select mr_crab_control
  colcon test-result --verbose
  python3 cpp/mr_crab_control/test/compare_with_python.py
fi
