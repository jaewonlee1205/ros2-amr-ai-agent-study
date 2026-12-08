// 격자 A* 경로 탐색. ROS 에 의존하지 않는 라이브러리 (단위 테스트 대상).
//
// 비용 격자는 Nav2 코스트맵과 같은 규칙을 쓴다.
//   0         빈 칸
//   1 ~ 252   장애물 근처 (inflation). 클수록 가깝다
//   253       로봇 중심이 들어가면 몸체가 장애물에 닿는 칸 (inscribed)
//   254       장애물 (lethal)
//   255       미탐색 (unknown)
// 한 칸 이동 비용 = 거리(1 또는 √2) × (1 + cost_weight × cost / 252)
// cost_weight 가 0 이면 가장 짧은 길, 클수록 장애물에서 먼 길(통로 가운데)을 고른다.
#pragma once

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

namespace amr_nav_cpp
{

constexpr uint8_t FREE = 0;
constexpr uint8_t INSCRIBED = 253;
constexpr uint8_t LETHAL = 254;
constexpr uint8_t UNKNOWN = 255;

struct Grid
{
  int width = 0;
  int height = 0;
  std::vector<uint8_t> cost;   // cost[y * width + x]

  bool inside(int x, int y) const {return x >= 0 && y >= 0 && x < width && y < height;}
  uint8_t at(int x, int y) const {return cost[static_cast<size_t>(y) * width + x];}
};

struct AStarParams
{
  bool allow_unknown = false;      // 미탐색 칸을 지나갈 수 있는가
  bool diagonal = true;            // 8방향 이동
  double cost_weight = 3.0;        // 코스트(장애물 근접) 벌점의 크기
  double heuristic_weight = 1.0;   // 1.0 이면 최적 경로. 크면 빨리 찾지만 최적이 아닐 수 있다
  int max_expansions = 2000000;    // 이만큼 펼쳐도 못 찾으면 실패 (시간 제한 역할)
};

enum class Status { OK, START_BLOCKED, GOAL_BLOCKED, OUT_OF_MAP, NO_PATH, CANCELLED, LIMIT };

struct Result
{
  Status status = Status::NO_PATH;
  std::vector<std::pair<int, int>> cells;   // 시작 → 목표 (x, y)
  double cost = 0.0;                        // 경로 비용 (칸 단위)
  int expansions = 0;                       // 펼친 노드 수 (탐색량)
};

// 칸이 지나갈 수 있는지 (로봇 중심 기준)
bool traversable(uint8_t c, const AStarParams & p);

// 두 칸 사이 휴리스틱 (8방향이면 옥타일 거리, 4방향이면 맨해튼 거리)
double heuristic(int x0, int y0, int x1, int y1, bool diagonal);

// A* 탐색. cancel 이 true 를 돌려주면 중단한다 (Nav2 가 새 목표를 받았을 때 등).
Result plan(
  const Grid & grid, std::pair<int, int> start, std::pair<int, int> goal,
  const AStarParams & params, const std::function<bool()> & cancel = nullptr);

// 경로 길이 (칸 단위, 대각선 √2)
double path_length(const std::vector<std::pair<int, int>> & cells);

const char * status_name(Status s);

}  // namespace amr_nav_cpp
