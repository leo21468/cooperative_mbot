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

// The auctioneer drops bids from robots that are busy or already failed this target.
TEST(EligibleBids, ExcludedRobotsCannotWin) {
  const std::vector<Bid> bids{{1, 0.5}, {2, 1.0}, {3, 2.0}};
  auto w = select_winner(eligible_bids(bids, {1}));          // robot 1 busy
  ASSERT_TRUE(w.has_value());
  EXPECT_EQ(w->robot_id, 2);
  EXPECT_EQ(eligible_bids(bids, {}).size(), 3u);
  EXPECT_FALSE(select_winner(eligible_bids(bids, {1, 2, 3})).has_value());   // nobody left: queue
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

// ---- plan_to_standoff: what the bidder bids and drives ----
// Same layout as maps/board_demo: 4.5 x 3 m, 5 cm cells, origin (-0.5, -1.5),
// board at x = 0.75..0.85 m from the bottom edge up to y = 1.0 m.
static Grid board_grid() {
  Grid g; g.w = 90; g.h = 60; g.res = 0.05; g.ox = -0.5; g.oy = -1.5; g.data.assign(g.w * g.h, 0);
  for (int y = 0; y < g.h; ++y)
    for (int x = 0; x < g.w; ++x) {
      const Point c = cell_to_world(g, x, y);
      if (c.x >= 0.75 && c.x <= 0.85 && c.y <= 1.0) g.data[y * g.w + x] = 100;
    }
  return g;
}
static double board_clearance(const Point &p) {   // distance from p to the board rectangle
  const double dx = std::max({0.75 - p.x, 0.0, p.x - 0.85});
  const double dy = std::max({-1.5 - p.y, 0.0, p.y - 1.0});
  return std::hypot(dx, dy);
}
constexpr double kStandoff = 0.3, kInflate = 0.2, kSpacing = 0.5;

TEST(PlanToStandoff, OpenFieldStopsStandoffShortOnTheStraightLine) {
  auto g = make_grid(40, 40, 0.05);
  auto p = plan_to_standoff(g, {0.125, 0.125}, {1.625, 0.125}, kStandoff, kInflate, kSpacing);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->cost, 1.2, 1e-9);
  EXPECT_NEAR(p->waypoints.back().x, 1.325, 1e-9);   // exact stop point, not a cell centre
  EXPECT_NEAR(p->waypoints.back().y, 0.125, 1e-9);
}

// Target right behind the board: the stop point straight in front of robot 1 is inside the
// inflated board. The robot must go around and stop on the far side, and bid that long way.
TEST(PlanToStandoff, TargetBehindBoardIsReachedFromTheOpenSide) {
  auto g = board_grid();
  const Point target{1.0, 0.0};
  auto p = plan_to_standoff(g, {0.0, 0.0}, target, kStandoff, kInflate, kSpacing);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(distance_cost(p->waypoints.back(), target), kStandoff, 1e-9);
  EXPECT_GT(p->waypoints.back().x, 1.05);   // right of the inflated board
  EXPECT_GT(p->cost, 2.0);                  // straight line is only 1.0
}

TEST(PlanToStandoff, NoReachableStopPointReturnsNullopt) {
  auto g = board_grid();
  for (int y = 0; y < g.h; ++y) g.data[y * g.w + 25] = 100;   // close the gap above the board
  EXPECT_FALSE(plan_to_standoff(g, {0.0, 0.0}, {1.6, 0.0}, kStandoff, kInflate, kSpacing).has_value());
}

TEST(PlanToStandoff, RobotParkedNextToBoardCanLeave) {
  auto g = board_grid();   // robot 10 cm from the board, inside its 20 cm inflation
  auto p = plan_to_standoff(g, {0.65, 0.0}, {-0.3, 0.0}, kStandoff, kInflate, kSpacing);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->cost, 0.65, 0.05);
}

TEST(PlanToStandoff, AlreadyWithinStandoffStaysPut) {
  auto g = board_grid();
  auto p = plan_to_standoff(g, {0.0, 0.0}, {0.2, 0.0}, kStandoff, kInflate, kSpacing);
  ASSERT_TRUE(p.has_value());
  ASSERT_EQ(p->waypoints.size(), 1u);
  EXPECT_DOUBLE_EQ(p->waypoints[0].x, 0.0);
  EXPECT_DOUBLE_EQ(p->cost, 0.0);
}

// The controller drives straight between waypoints, so every segment it drives (not just the
// A* cells) must keep the inflation margin around the board corner. Fixed-stride downsampling
// cut this to about 0.10 m.
TEST(PlanToStandoff, DrivenSegmentsKeepInflationMargin) {
  auto g = board_grid();
  const Point start{0.0, 0.0};
  auto p = plan_to_standoff(g, start, {1.6, 0.0}, kStandoff, kInflate, kSpacing);
  ASSERT_TRUE(p.has_value());
  Point a = start;
  double min_clear = 1e9;
  for (const auto &b : p->waypoints) {
    EXPECT_LE(distance_cost(a, b), kSpacing + 1e-9);
    for (int i = 0; i <= 100; ++i)
      min_clear = std::min(min_clear, board_clearance({a.x + (b.x - a.x) * i / 100.0,
                                                       a.y + (b.y - a.y) * i / 100.0}));
    a = b;
  }
  EXPECT_GE(min_clear, kInflate - g.res);   // within one cell of the inflation radius
}
