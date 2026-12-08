#include <gtest/gtest.h>

#include <cmath>

#include "amr_nav_cpp/astar.hpp"

using amr_nav_cpp::AStarParams;
using amr_nav_cpp::Grid;
using amr_nav_cpp::Status;

static Grid empty_grid(int w, int h)
{
  Grid g;
  g.width = w;
  g.height = h;
  g.cost.assign(static_cast<size_t>(w) * h, amr_nav_cpp::FREE);
  return g;
}

static void set(Grid & g, int x, int y, uint8_t c) {g.cost[static_cast<size_t>(y) * g.width + x] = c;}

TEST(AStar, StraightLineOnEmptyGrid)
{
  Grid g = empty_grid(20, 10);
  AStarParams p;
  auto r = amr_nav_cpp::plan(g, {0, 5}, {19, 5}, p);
  ASSERT_EQ(r.status, Status::OK);
  EXPECT_EQ(r.cells.front(), std::make_pair(0, 5));
  EXPECT_EQ(r.cells.back(), std::make_pair(19, 5));
  EXPECT_NEAR(amr_nav_cpp::path_length(r.cells), 19.0, 1e-9);
}

TEST(AStar, DiagonalIsOctile)
{
  Grid g = empty_grid(10, 10);
  AStarParams p;
  p.cost_weight = 0.0;
  auto r = amr_nav_cpp::plan(g, {0, 0}, {9, 9}, p);
  ASSERT_EQ(r.status, Status::OK);
  EXPECT_NEAR(amr_nav_cpp::path_length(r.cells), 9.0 * std::sqrt(2.0), 1e-9);
}

TEST(AStar, GoesAroundWallThroughGap)
{
  Grid g = empty_grid(20, 20);
  for (int y = 0; y < 20; ++y) {
    if (y != 15) {set(g, 10, y, amr_nav_cpp::LETHAL);}
  }
  AStarParams p;
  auto r = amr_nav_cpp::plan(g, {2, 2}, {17, 2}, p);
  ASSERT_EQ(r.status, Status::OK);
  bool through_gap = false;
  for (auto & c : r.cells) {
    EXPECT_NE(g.at(c.first, c.second), amr_nav_cpp::LETHAL);
    if (c == std::make_pair(10, 15)) {through_gap = true;}
  }
  EXPECT_TRUE(through_gap);
}

TEST(AStar, NoCornerCutting)
{
  Grid g = empty_grid(3, 3);
  set(g, 1, 0, amr_nav_cpp::LETHAL);
  set(g, 0, 1, amr_nav_cpp::LETHAL);
  AStarParams p;
  auto r = amr_nav_cpp::plan(g, {0, 0}, {2, 2}, p);
  EXPECT_EQ(r.status, Status::NO_PATH);   // (0,0) 에서 (1,1) 로 대각선 이동은 모서리를 깎는다
}

TEST(AStar, BlockedStartGoalAndUnknown)
{
  Grid g = empty_grid(5, 5);
  set(g, 4, 4, amr_nav_cpp::INSCRIBED);
  set(g, 2, 2, amr_nav_cpp::UNKNOWN);
  AStarParams p;
  EXPECT_EQ(amr_nav_cpp::plan(g, {0, 0}, {4, 4}, p).status, Status::GOAL_BLOCKED);
  EXPECT_EQ(amr_nav_cpp::plan(g, {4, 4}, {0, 0}, p).status, Status::START_BLOCKED);
  EXPECT_EQ(amr_nav_cpp::plan(g, {0, 0}, {2, 2}, p).status, Status::GOAL_BLOCKED);
  p.allow_unknown = true;
  EXPECT_EQ(amr_nav_cpp::plan(g, {0, 0}, {2, 2}, p).status, Status::OK);
  EXPECT_EQ(amr_nav_cpp::plan(g, {0, 0}, {7, 2}, p).status, Status::OUT_OF_MAP);
}

TEST(AStar, CostWeightPrefersAisleCenter)
{
  // 폭 5칸 통로. 위·아래 벽 근처 칸은 코스트가 높다
  Grid g = empty_grid(30, 7);
  for (int x = 0; x < 30; ++x) {
    set(g, x, 0, amr_nav_cpp::LETHAL);
    set(g, x, 6, amr_nav_cpp::LETHAL);
    set(g, x, 1, 200);
    set(g, x, 5, 200);
    set(g, x, 2, 80);
    set(g, x, 4, 80);
  }
  AStarParams p;
  p.cost_weight = 3.0;
  auto r = amr_nav_cpp::plan(g, {0, 2}, {29, 2}, p);
  ASSERT_EQ(r.status, Status::OK);
  int center = 0;
  for (auto & c : r.cells) {center += (c.second == 3);}
  EXPECT_GT(center, 20);                   // 대부분 가운데 줄(y=3)로 간다
  p.cost_weight = 0.0;
  auto r0 = amr_nav_cpp::plan(g, {0, 2}, {29, 2}, p);
  EXPECT_LE(amr_nav_cpp::path_length(r0.cells), amr_nav_cpp::path_length(r.cells));
}

TEST(AStar, CancelStopsSearch)
{
  Grid g = empty_grid(300, 300);
  for (int y = 0; y < 299; ++y) {set(g, 150, y, amr_nav_cpp::LETHAL);}   // 맨 위 한 칸만 열린 벽: 탐색량이 많다
  AStarParams p;
  int calls = 0;
  auto r = amr_nav_cpp::plan(g, {0, 0}, {299, 0}, p, [&]() {return ++calls >= 2;});
  EXPECT_EQ(r.status, Status::CANCELLED);
}

TEST(AStar, WeightedHeuristicExpandsLess)
{
  Grid g = empty_grid(200, 200);
  for (int y = 20; y < 200; ++y) {set(g, 100, y, amr_nav_cpp::LETHAL);}
  AStarParams p;
  auto r1 = amr_nav_cpp::plan(g, {10, 150}, {190, 150}, p);
  p.heuristic_weight = 2.0;
  auto r2 = amr_nav_cpp::plan(g, {10, 150}, {190, 150}, p);
  ASSERT_EQ(r1.status, Status::OK);
  ASSERT_EQ(r2.status, Status::OK);
  EXPECT_LT(r2.expansions, r1.expansions);
  EXPECT_GE(r2.cost + 1e-9, r1.cost);      // 빨리 찾지만 비용은 같거나 크다
}

#include "amr_nav_cpp/inflation.hpp"

TEST(Inflation, CostCurveMatchesNav2Formula)
{
  amr_nav_cpp::InflationParams p;   // inscribed 0.22, inflation 0.70, scaling 3.0
  EXPECT_EQ(amr_nav_cpp::inflation_cost(0.0, p), amr_nav_cpp::LETHAL);
  EXPECT_EQ(amr_nav_cpp::inflation_cost(0.2, p), amr_nav_cpp::INSCRIBED);
  EXPECT_EQ(amr_nav_cpp::inflation_cost(0.6, p), 80);    // 252 * exp(-3 * 0.38) = 80.6
  EXPECT_EQ(amr_nav_cpp::inflation_cost(0.75, p), amr_nav_cpp::FREE);
}

TEST(Inflation, AisleCenterCost)
{
  // 폭 1.2 m 통로 (해상도 0.05: 24칸) 양쪽 벽. 가운데는 벽에서 0.6 m
  const int w = 10, h = 26;
  std::vector<uint8_t> occ(w * h, 0);
  for (int x = 0; x < w; ++x) {
    occ[x] = 1;
    occ[(h - 1) * w + x] = 1;
  }
  amr_nav_cpp::InflationParams p;
  auto g = amr_nav_cpp::inflate(w, h, occ, p);
  EXPECT_EQ(g.at(5, 0), amr_nav_cpp::LETHAL);
  EXPECT_EQ(g.at(5, 3), amr_nav_cpp::INSCRIBED);       // 벽에서 0.15 m
  EXPECT_GT(g.at(5, 12), 60);                          // 가운데 근처도 비용이 남는다 (0.70 m 반경)
  EXPECT_LT(g.at(5, 12), 120);
}
