// LaserScan 거리 배열에서 각도 구간의 최소 거리를 구하는 함수.
// ROS 헤더를 쓰지 않으므로 노드 없이 단위 테스트할 수 있다.
#pragma once

#include <cmath>
#include <limits>
#include <vector>

namespace amr_sensors
{

struct SectorResult
{
  float min_range = std::numeric_limits<float>::infinity();  // 유효 측정이 없으면 inf
  int valid_count = 0;                                         // 구간 안 유효 측정 개수
};

// 각도를 (-pi, pi] 범위로 바꾼다.
inline double normalize_angle(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a <= -M_PI) {a += 2.0 * M_PI;}
  return a;
}

// center_rad 를 중심으로 +-half_width_rad 안에 있는 빔의 최소 거리.
// range_min 미만, range_max 초과, NaN, inf 는 무효로 본다.
// 스캔이 0 ~ 2pi 로 들어오는 경우(TurtleBot3 LDS)에도 정면 구간이 맞게 잡힌다.
inline SectorResult sector_min(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double center_rad, double half_width_rad, float range_min, float range_max)
{
  SectorResult out;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double angle = angle_min + angle_increment * static_cast<double>(i);
    const double diff = normalize_angle(angle - center_rad);
    if (std::fabs(diff) > half_width_rad + 1e-9) {continue;}  // 1e-9: 경계 빔 부동소수 오차 보정
    const float r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {continue;}
    ++out.valid_count;
    if (r < out.min_range) {out.min_range = r;}
  }
  return out;
}

}  // namespace amr_sensors
