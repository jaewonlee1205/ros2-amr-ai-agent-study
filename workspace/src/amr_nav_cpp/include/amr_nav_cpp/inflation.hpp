// Nav2 inflation layer 와 같은 식으로 장애물 주변 비용을 계산한다 (오프라인 시험·학습용).
//
//   거리 d <= inscribed_radius                 : 253 (로봇 몸체가 닿는다)
//   inscribed_radius < d <= inflation_radius   : 252 × exp(-cost_scaling_factor × (d - inscribed_radius))
//   d > inflation_radius                       : 0
// Nav2 는 이 계산을 코스트맵 갱신마다 한다. 여기서는 저장된 지도에 한 번 적용해
// "이 통로 가운데 칸의 비용이 얼마인가" 를 숫자로 확인한다.
#pragma once

#include <cstdint>
#include <vector>

#include "amr_nav_cpp/astar.hpp"

namespace amr_nav_cpp
{

struct InflationParams
{
  double resolution = 0.05;           // m/칸
  double inscribed_radius = 0.22;     // m. 로봇 중심에서 몸체 가장 먼 점까지 (Waffle 약 0.22)
  double inflation_radius = 0.70;     // m
  double cost_scaling_factor = 3.0;   // 클수록 비용이 빨리 줄어든다
};

// 거리(m) → 비용
uint8_t inflation_cost(double distance, const InflationParams & p);

// occupancy: 칸마다 0 빈 칸, 1 장애물, 2 미탐색.  반환: Nav2 규칙 비용 격자
Grid inflate(int width, int height, const std::vector<uint8_t> & occupancy, const InflationParams & p);

}  // namespace amr_nav_cpp
