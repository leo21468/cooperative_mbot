// gtest for the pure auction functions (extra credit: automated tests).
//   colcon test --packages-select coop_control && colcon test-result --verbose
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "coop_control/auction_core.hpp"

using namespace coop_control;

TEST(SelectWinner, LowestCostWins) {
  auto w = select_winner({{1, 2.0}, {2, 0.5}});
  ASSERT_TRUE(w.has_value());
  EXPECT_EQ(w->robot_id, 2);
  EXPECT_DOUBLE_EQ(w->cost, 0.5);
}

TEST(SelectWinner, TieGoesToSmallerId) {
  auto w = select_winner({{2, 1.0}, {1, 1.0}});
  ASSERT_TRUE(w.has_value());
  EXPECT_EQ(w->robot_id, 1);
}

TEST(SelectWinner, NoBids) {
  EXPECT_FALSE(select_winner({}).has_value());
}

TEST(SelectWinner, SingleBid) {
  auto w = select_winner({{7, 3.0}});
  ASSERT_TRUE(w.has_value());
  EXPECT_EQ(w->robot_id, 7);
}

// A robot with a broken pose (NaN from AMCL/TF) must never win, whatever the bid order.
TEST(SelectWinner, IgnoresNonFiniteCosts) {
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  for (const auto &bids : std::vector<std::vector<Bid>>{
           {{1, nan}, {2, 0.5}}, {{2, 0.5}, {1, nan}}, {{1, inf}, {2, 0.5}}}) {
    auto w = select_winner(bids);
    ASSERT_TRUE(w.has_value());
    EXPECT_EQ(w->robot_id, 2);
    EXPECT_DOUBLE_EQ(w->cost, 0.5);
  }
  EXPECT_FALSE(select_winner({{1, nan}, {2, inf}}).has_value());  // all invalid -> re-broadcast
}

// Three or more robots: the lowest cost wins and ties go to the smaller id in any input order.
TEST(SelectWinner, MultiRobotTieIsOrderIndependent) {
  auto by_id = [](const Bid &a, const Bid &b) { return a.robot_id < b.robot_id; };
  std::vector<Bid> bids{{1, 1.0}, {2, 2.0}, {3, 1.0}};
  do {
    auto w = select_winner(bids);
    ASSERT_TRUE(w.has_value());
    EXPECT_EQ(w->robot_id, 1);
    EXPECT_DOUBLE_EQ(w->cost, 1.0);
  } while (std::next_permutation(bids.begin(), bids.end(), by_id));
}

TEST(DistanceCost, Euclidean) {
  EXPECT_DOUBLE_EQ(distance_cost({0, 0}, {3, 4}), 5.0);
  EXPECT_DOUBLE_EQ(distance_cost({1, 1}, {1, 1}), 0.0);
}

TEST(ApproachPoint, StopsStandoffBeforeTarget) {
  Point p = approach_point({0, 0}, {2, 0}, 0.3);
  EXPECT_NEAR(p.x, 1.7, 1e-9);
  EXPECT_NEAR(p.y, 0.0, 1e-9);
}

TEST(ApproachPoint, AlreadyCloseStaysPut) {
  Point p = approach_point({0, 0}, {0.1, 0}, 0.3);
  EXPECT_NEAR(p.x, 0.0, 1e-9);
}

TEST(WrapAngle, Range) {
  EXPECT_NEAR(wrap_angle(3 * M_PI), M_PI, 1e-9);
  EXPECT_NEAR(wrap_angle(-3 * M_PI), -M_PI, 1e-9);
  EXPECT_NEAR(wrap_angle(0.5), 0.5, 1e-12);
}

TEST(HeadingTo, Quadrants) {
  EXPECT_NEAR(heading_to({0, 0}, {0, 1}), M_PI / 2, 1e-9);
  EXPECT_NEAR(heading_to({0, 0}, {-1, 0}), M_PI, 1e-9);
}

// ---- grid A* ----
static Grid make_grid(int w, int h, double res = 0.1) {
  Grid g; g.w = w; g.h = h; g.res = res; g.ox = 0; g.oy = 0; g.data.assign(w * h, 0);
  return g;
}

TEST(GridPath, StraightOnEmptyGrid) {
  auto g = make_grid(20, 20);
  auto p = grid_path(g, {0.05, 0.05}, {1.05, 0.05}, 0.0);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(path_length(*p), 1.0, 1e-9);
}

TEST(GridPath, GoesAroundWall) {
  auto g = make_grid(20, 20);
  for (int y = 0; y < 15; ++y) g.data[y * 20 + 10] = 100;   // wall at x=10, gap at the top
  auto p = grid_path(g, {0.55, 0.05}, {1.55, 0.05}, 0.0);
  ASSERT_TRUE(p.has_value());
  EXPECT_GT(path_length(*p), 2.0);                            // much longer than 1.0 straight
  EXPECT_LT(path_length(*p), 5.0);
}

TEST(GridPath, UnreachableReturnsNullopt) {
  auto g = make_grid(20, 20);
  for (int y = 0; y < 20; ++y) g.data[y * 20 + 10] = 100;   // full wall
  EXPECT_FALSE(grid_path(g, {0.55, 0.05}, {1.55, 0.05}, 0.0).has_value());
}

TEST(GridPath, OffMapReturnsNullopt) {
  auto g = make_grid(20, 20);
  EXPECT_FALSE(grid_path(g, {-1.0, 0.0}, {1.0, 0.0}, 0.0).has_value());
}

TEST(GridPath, InflationBlocksNarrowGap) {
  auto g = make_grid(20, 20);
  for (int y = 0; y < 20; ++y) if (y != 10) g.data[y * 20 + 10] = 100;  // 1-cell gap
  EXPECT_TRUE(grid_path(g, {0.55, 1.05}, {1.55, 1.05}, 0.0).has_value());
  EXPECT_FALSE(grid_path(g, {0.55, 1.05}, {1.55, 1.05}, 0.15).has_value());
}

TEST(Downsample, KeepsEndpoints) {
  std::vector<Point> p; for (int i = 0; i <= 25; ++i) p.push_back({i * 0.1, 0});
  auto d = downsample(p, 10);
  EXPECT_EQ(d.size(), 4u);
  EXPECT_NEAR(d.back().x, 2.5, 1e-9);
}
