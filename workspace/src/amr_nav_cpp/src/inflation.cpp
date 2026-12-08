#include "amr_nav_cpp/inflation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace amr_nav_cpp
{

uint8_t inflation_cost(double d, const InflationParams & p)
{
  if (d <= 0.0) {
    return LETHAL;
  }
  if (d <= p.inscribed_radius) {
    return INSCRIBED;
  }
  if (d > p.inflation_radius) {
    return FREE;
  }
  const double c = 252.0 * std::exp(-p.cost_scaling_factor * (d - p.inscribed_radius));
  return static_cast<uint8_t>(std::max(1.0, std::floor(c)));
}

Grid inflate(int w, int h, const std::vector<uint8_t> & occ, const InflationParams & p)
{
  // 가장 가까운 장애물 칸까지의 거리: 반경 안의 장애물만 훑는 단순한 방법 (지도 1장에 1번이므로 충분)
  Grid g;
  g.width = w;
  g.height = h;
  g.cost.assign(static_cast<size_t>(w) * h, FREE);
  const int r = static_cast<int>(std::ceil(p.inflation_radius / p.resolution));
  std::vector<double> dist(static_cast<size_t>(w) * h, std::numeric_limits<double>::infinity());
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (occ[static_cast<size_t>(y) * w + x] != 1) {
        continue;
      }
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          if (nx < 0 || ny < 0 || nx >= w || ny >= h) {
            continue;
          }
          const double d = std::hypot(dx, dy) * p.resolution;
          double & cur = dist[static_cast<size_t>(ny) * w + nx];
          cur = std::min(cur, d);
        }
      }
    }
  }
  for (size_t i = 0; i < g.cost.size(); ++i) {
    if (occ[i] == 2) {
      g.cost[i] = UNKNOWN;
    } else {
      g.cost[i] = inflation_cost(dist[i], p);
    }
  }
  return g;
}

}  // namespace amr_nav_cpp
