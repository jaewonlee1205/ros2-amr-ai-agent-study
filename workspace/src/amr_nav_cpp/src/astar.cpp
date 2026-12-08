#include "amr_nav_cpp/astar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace amr_nav_cpp
{

bool traversable(uint8_t c, const AStarParams & p)
{
  if (c == UNKNOWN) {
    return p.allow_unknown;
  }
  return c < INSCRIBED;
}

double heuristic(int x0, int y0, int x1, int y1, bool diagonal)
{
  const double dx = std::abs(x1 - x0);
  const double dy = std::abs(y1 - y0);
  if (!diagonal) {
    return dx + dy;
  }
  // 옥타일 거리: 대각선으로 min(dx, dy) 칸, 나머지는 직선
  return (dx + dy) + (std::sqrt(2.0) - 2.0) * std::min(dx, dy);
}

namespace
{
struct Node
{
  double f;
  double h;
  int idx;
  // priority_queue 는 큰 값이 먼저 나오므로 비교를 뒤집는다. f 가 같으면 h 가 작은(목표에 가까운) 쪽 먼저
  bool operator<(const Node & o) const {return f > o.f || (f == o.f && h > o.h);}
};
}  // namespace

Result plan(
  const Grid & g, std::pair<int, int> start, std::pair<int, int> goal,
  const AStarParams & p, const std::function<bool()> & cancel)
{
  Result r;
  const auto [sx, sy] = start;
  const auto [gx, gy] = goal;
  if (!g.inside(sx, sy) || !g.inside(gx, gy)) {
    r.status = Status::OUT_OF_MAP;
    return r;
  }
  if (!traversable(g.at(sx, sy), p)) {
    r.status = Status::START_BLOCKED;
    return r;
  }
  if (!traversable(g.at(gx, gy), p)) {
    r.status = Status::GOAL_BLOCKED;
    return r;
  }

  const int n = g.width * g.height;
  const double INF = std::numeric_limits<double>::infinity();
  std::vector<double> gcost(n, INF);
  std::vector<int> parent(n, -1);
  std::vector<uint8_t> closed(n, 0);
  auto index = [&](int x, int y) {return y * g.width + x;};

  static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  const int dirs = p.diagonal ? 8 : 4;

  std::priority_queue<Node> open;
  const int s = index(sx, sy);
  const int goal_idx = index(gx, gy);
  gcost[s] = 0.0;
  const double h0 = p.heuristic_weight * heuristic(sx, sy, gx, gy, p.diagonal);
  open.push({h0, h0, s});

  while (!open.empty()) {
    const Node cur = open.top();
    open.pop();
    if (closed[cur.idx]) {
      continue;   // 같은 칸이 더 싼 비용으로 이미 처리됨 (지연 삭제)
    }
    closed[cur.idx] = 1;
    if (++r.expansions > p.max_expansions) {
      r.status = Status::LIMIT;
      return r;
    }
    if (cancel && (r.expansions % 1000 == 0) && cancel()) {
      r.status = Status::CANCELLED;
      return r;
    }
    if (cur.idx == goal_idx) {
      break;
    }
    const int cx = cur.idx % g.width;
    const int cy = cur.idx / g.width;
    for (int k = 0; k < dirs; ++k) {
      const int nx = cx + DX[k];
      const int ny = cy + DY[k];
      if (!g.inside(nx, ny)) {
        continue;
      }
      const uint8_t c = g.at(nx, ny);
      if (!traversable(c, p)) {
        continue;
      }
      if (k >= 4) {
        // 대각선으로 모서리를 깎지 않는다: 옆 두 칸이 모두 지나갈 수 있어야 한다
        if (!traversable(g.at(cx + DX[k], cy), p) || !traversable(g.at(cx, cy + DY[k]), p)) {
          continue;
        }
      }
      const int ni = index(nx, ny);
      if (closed[ni]) {
        continue;
      }
      const double step = (k < 4) ? 1.0 : std::sqrt(2.0);
      const double penalty = (c == UNKNOWN) ? 1.0 : static_cast<double>(c) / 252.0;
      const double ng = gcost[cur.idx] + step * (1.0 + p.cost_weight * penalty);
      if (ng < gcost[ni]) {
        gcost[ni] = ng;
        parent[ni] = cur.idx;
        const double h = p.heuristic_weight * heuristic(nx, ny, gx, gy, p.diagonal);
        open.push({ng + h, h, ni});
      }
    }
  }

  if (parent[goal_idx] < 0 && goal_idx != s) {
    r.status = Status::NO_PATH;
    return r;
  }
  for (int i = goal_idx; i != -1; i = parent[i]) {
    r.cells.emplace_back(i % g.width, i / g.width);
    if (i == s) {
      break;
    }
  }
  std::reverse(r.cells.begin(), r.cells.end());
  r.cost = gcost[goal_idx];
  r.status = Status::OK;
  return r;
}

double path_length(const std::vector<std::pair<int, int>> & cells)
{
  double len = 0.0;
  for (size_t i = 1; i < cells.size(); ++i) {
    len += std::hypot(cells[i].first - cells[i - 1].first, cells[i].second - cells[i - 1].second);
  }
  return len;
}

const char * status_name(Status s)
{
  switch (s) {
    case Status::OK: return "OK";
    case Status::START_BLOCKED: return "START_BLOCKED";
    case Status::GOAL_BLOCKED: return "GOAL_BLOCKED";
    case Status::OUT_OF_MAP: return "OUT_OF_MAP";
    case Status::NO_PATH: return "NO_PATH";
    case Status::CANCELLED: return "CANCELLED";
    case Status::LIMIT: return "LIMIT";
  }
  return "?";
}

}  // namespace amr_nav_cpp
