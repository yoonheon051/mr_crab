// 시험용 검사 매크로 (ROS·gtest 불필요). 실패를 세어 두었다가 check_summary() 가 종료 코드를 정한다
#pragma once

#include <cmath>
#include <cstdio>

namespace mr_crab_test
{
inline int g_fail = 0;

/// 실패가 있으면 개수를 출력하고 1, 없으면 "모두 통과" 와 0
inline int check_summary()
{
  if (g_fail) {
    std::printf("%d 개 실패\n", g_fail);
    return 1;
  }
  std::printf("모두 통과\n");
  return 0;
}
}  // namespace mr_crab_test

#define CHECK(cond) do {if (!(cond)) { \
  std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++mr_crab_test::g_fail;}} while (0)
#define CHECK_NEAR(a, b, tol) do {const double a_ = (a), b_ = (b); if (!(std::fabs(a_ - b_) <= (tol))) { \
  std::printf("FAIL %s:%d: %s = %.10g, expected %.10g\n", __FILE__, __LINE__, #a, a_, b_); ++mr_crab_test::g_fail;}} while (0)
