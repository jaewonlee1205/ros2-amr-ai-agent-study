#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "amr_sensors_cpp/scan_utils.hpp"

using amr_sensors::sector_min;

namespace
{
// 360개 빔, 1도 간격, 0 ~ 359도 (TurtleBot3 LDS 와 같은 배치)
std::vector<float> make_scan(float value) {return std::vector<float>(360, value);}
constexpr double kInc = M_PI / 180.0;
constexpr double kDeg = M_PI / 180.0;
}  // namespace

TEST(SectorMin, FindsMinimumInFront)
{
  auto r = make_scan(3.0f);
  r[5] = 1.0f;      // +5도 (왼쪽 앞)
  r[355] = 0.8f;    // -5도 (오른쪽 앞): 0~2pi 스캔에서 정면 구간이 0도를 넘어가는 경우
  const auto out = sector_min(r, 0.0, kInc, 0.0, 30 * kDeg, 0.12f, 3.5f);
  EXPECT_FLOAT_EQ(out.min_range, 0.8f);
  EXPECT_EQ(out.valid_count, 61);  // -30 ~ +30 도
}

TEST(SectorMin, IgnoresInvalidReadings)
{
  auto r = make_scan(2.0f);
  r[0] = std::numeric_limits<float>::infinity();
  r[1] = std::nanf("");
  r[2] = 0.05f;     // range_min 미만
  const auto out = sector_min(r, 0.0, kInc, 0.0, 3 * kDeg, 0.12f, 3.5f);
  EXPECT_FLOAT_EQ(out.min_range, 2.0f);
  EXPECT_EQ(out.valid_count, 4);   // -3,-2,-1,+3 도만 유효
}

TEST(SectorMin, LeftSector)
{
  auto r = make_scan(3.0f);
  r[90] = 0.5f;
  r[270] = 0.2f;    // 오른쪽은 왼쪽 구간에 들어가면 안 됨
  const auto out = sector_min(r, 0.0, kInc, M_PI / 2.0, 30 * kDeg, 0.12f, 3.5f);
  EXPECT_FLOAT_EQ(out.min_range, 0.5f);
}

TEST(SectorMin, NoValidReadingsReturnsInf)
{
  auto r = make_scan(std::numeric_limits<float>::infinity());
  const auto out = sector_min(r, 0.0, kInc, 0.0, 30 * kDeg, 0.12f, 3.5f);
  EXPECT_TRUE(std::isinf(out.min_range));
  EXPECT_EQ(out.valid_count, 0);
}

TEST(NormalizeAngle, WrapsIntoRange)
{
  EXPECT_NEAR(amr_sensors::normalize_angle(3 * M_PI), M_PI, 1e-9);
  EXPECT_NEAR(amr_sensors::normalize_angle(-3 * M_PI / 2), M_PI / 2, 1e-9);
}
