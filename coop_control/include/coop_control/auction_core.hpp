// auction_core.hpp  (owner: B)
//
// Pure functions for the auction: winner selection, costs, approach point and
// an A* planner on an occupancy grid. No ROS here so everything is unit-tested
// with gtest (test/test_auction_core.cpp) and shared by bidder and auctioneer.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <queue>
#include <set>
#include <utility>
#include <vector>

namespace coop_control {

struct Bid {
  uint8_t robot_id;
  double cost;
};

struct Point {
  double x;
  double y;
};

/// Lowest cost wins; ties go to the smaller robot_id. Non-finite costs (NaN/inf, e.g. from a
/// broken pose) are ignored. nullopt if there are no valid bids.
inline std::optional<Bid> select_winner(const std::vector<Bid> &bids) {
  std::optional<Bid> best;
  for (const auto &b : bids) {
    if (!std::isfinite(b.cost)) continue;
    if (!best || b.cost < best->cost || (b.cost == best->cost && b.robot_id < best->robot_id)) {
      best = b;
    }
  }
  return best;
}

/// Bids from robots not in `excluded` (busy with another target, or already failed this one).
inline std::vector<Bid> eligible_bids(const std::vector<Bid> &bids, const std::set<uint8_t> &excluded) {
  std::vector<Bid> out;
  for (const auto &b : bids)
    if (!excluded.count(b.robot_id)) out.push_back(b);
  return out;
}

inline double distance_cost(const Point &a, const Point &b) {
  return std::hypot(b.x - a.x, b.y - a.y);
}

inline double path_length(const std::vector<Point> &p) {
  double L = 0;
  for (size_t i = 1; i < p.size(); ++i) L += distance_cost(p[i - 1], p[i]);
  return L;
}

/// Point `standoff` metres before the target on the robot->target line.
inline Point approach_point(const Point &robot, const Point &target, double standoff) {
  const double dx = target.x - robot.x, dy = target.y - robot.y;
  const double d = std::hypot(dx, dy);
  if (d <= standoff || d < 1e-9) return robot;
  const double k = (d - standoff) / d;
  return {robot.x + k * dx, robot.y + k * dy};
}

inline double heading_to(const Point &from, const Point &to) {
  return std::atan2(to.y - from.y, to.x - from.x);
}

inline double wrap_angle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

// ---------------------------------------------------------------------------
// Occupancy grid + A*  (same layout as nav_msgs/OccupancyGrid: row-major, data[y*w+x])
// ---------------------------------------------------------------------------
struct Grid {
  int w = 0, h = 0;
  double res = 0.05;        // m / cell
  double ox = 0, oy = 0;    // world coords of cell (0,0) corner
  std::vector<int8_t> data; // -1 unknown, 0 free, 100 occupied
};

inline bool world_to_cell(const Grid &g, const Point &p, int &cx, int &cy) {
  cx = static_cast<int>(std::floor((p.x - g.ox) / g.res));
  cy = static_cast<int>(std::floor((p.y - g.oy) / g.res));
  return cx >= 0 && cy >= 0 && cx < g.w && cy < g.h;
}
inline Point cell_to_world(const Grid &g, int cx, int cy) {
  return {g.ox + (cx + 0.5) * g.res, g.oy + (cy + 0.5) * g.res};
}

/// Blocked mask: occupied cells (>= occ_thresh) dilated by `inflate_m`.
/// Unknown cells count as free so a partially explored arena is still usable.
inline std::vector<uint8_t> inflate(const Grid &g, double inflate_m, int8_t occ_thresh = 50) {
  std::vector<uint8_t> blocked(g.w * g.h, 0);
  const int r = std::max(0, static_cast<int>(std::ceil(inflate_m / g.res)));
  for (int y = 0; y < g.h; ++y)
    for (int x = 0; x < g.w; ++x) {
      if (g.data[y * g.w + x] < occ_thresh) continue;
      for (int dy = -r; dy <= r; ++dy)
        for (int dx = -r; dx <= r; ++dx) {
          if (dx * dx + dy * dy > r * r) continue;
          const int nx = x + dx, ny = y + dy;
          if (nx >= 0 && ny >= 0 && nx < g.w && ny < g.h) blocked[ny * g.w + nx] = 1;
        }
    }
  return blocked;
}

namespace detail {
/// 8-connected A* over cells, no corner cutting. Stops at the first cell where `is_goal(x, y)`;
/// `h(x, y)` (in cells) must be admissible and consistent. Returns cell indices start..goal.
template <class IsGoal, class Heuristic>
std::optional<std::vector<int>> astar(const Grid &g, const std::vector<uint8_t> &blocked,
                                      int sx, int sy, IsGoal is_goal, Heuristic h) {
  const int N = g.w * g.h;
  auto id = [&](int x, int y) { return y * g.w + x; };
  std::vector<double> gcost(N, std::numeric_limits<double>::infinity());
  std::vector<int> parent(N, -1);
  std::vector<uint8_t> closed(N, 0);
  using QI = std::pair<double, int>;
  std::priority_queue<QI, std::vector<QI>, std::greater<QI>> open;
  gcost[id(sx, sy)] = 0;
  open.push({h(sx, sy), id(sx, sy)});

  const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  int goal = -1;
  while (!open.empty()) {
    const int cur = open.top().second; open.pop();
    if (closed[cur]) continue;
    closed[cur] = 1;
    const int cx = cur % g.w, cy = cur / g.w;
    if (is_goal(cx, cy)) { goal = cur; break; }
    for (int k = 0; k < 8; ++k) {
      const int nx = cx + DX[k], ny = cy + DY[k];
      if (nx < 0 || ny < 0 || nx >= g.w || ny >= g.h) continue;
      const int ni = id(nx, ny);
      if (blocked[ni] || closed[ni]) continue;
      if (k >= 4 && (blocked[id(cx + DX[k], cy)] || blocked[id(cx, cy + DY[k])])) continue; // no corner cutting
      const double step = (k < 4) ? 1.0 : std::sqrt(2.0);
      const double ng = gcost[cur] + step;
      if (ng < gcost[ni]) { gcost[ni] = ng; parent[ni] = cur; open.push({ng + h(nx, ny), ni}); }
    }
  }
  if (goal < 0) return std::nullopt;
  std::vector<int> cells;
  for (int c = goal; c != -1; c = parent[c]) cells.push_back(c);
  std::reverse(cells.begin(), cells.end());
  return cells;
}
}  // namespace detail

/// 8-connected A* from start to goal. Returns the path in world coordinates
/// (start cell centre ... goal cell centre) or nullopt when unreachable / off-map.
inline std::optional<std::vector<Point>> grid_path(const Grid &g, const Point &start,
                                                   const Point &goal, double inflate_m) {
  int sx, sy, gx, gy;
  if (g.w <= 0 || g.h <= 0) return std::nullopt;
  if (!world_to_cell(g, start, sx, sy) || !world_to_cell(g, goal, gx, gy)) return std::nullopt;
  const auto blocked = inflate(g, inflate_m);
  if (blocked[gy * g.w + gx]) return std::nullopt;   // goal inside an inflated wall
  auto is_goal = [&](int x, int y) { return x == gx && y == gy; };
  auto h = [&](int x, int y) {   // octile distance
    const double dx = std::abs(x - gx), dy = std::abs(y - gy);
    return (dx + dy) + (std::sqrt(2.0) - 2.0) * std::min(dx, dy);
  };
  auto cells = detail::astar(g, blocked, sx, sy, is_goal, h);
  if (!cells) return std::nullopt;
  std::vector<Point> path;
  for (int c : *cells) path.push_back(cell_to_world(g, c % g.w, c / g.w));
  return path;
}

/// Like inflate(), but inflated (not occupied) cells within `inflate_m` of `start` are cleared,
/// so a robot parked close to a wall can still drive away from it.
inline std::vector<uint8_t> planning_mask(const Grid &g, const Point &start, double inflate_m,
                                          int8_t occ_thresh = 50) {
  auto blocked = inflate(g, inflate_m, occ_thresh);
  int sx, sy;
  if (!world_to_cell(g, start, sx, sy) || !blocked[sy * g.w + sx]) return blocked;
  const int r = std::max(0, static_cast<int>(std::ceil(inflate_m / g.res)));
  for (int dy = -r; dy <= r; ++dy)
    for (int dx = -r; dx <= r; ++dx) {
      const int nx = sx + dx, ny = sy + dy;
      if (dx * dx + dy * dy > r * r || nx < 0 || ny < 0 || nx >= g.w || ny >= g.h) continue;
      if (g.data[ny * g.w + nx] < occ_thresh) blocked[ny * g.w + nx] = 0;
    }
  return blocked;
}

/// True if the straight segment a-b stays on the map and out of `blocked`.
inline bool segment_free(const Grid &g, const std::vector<uint8_t> &blocked, const Point &a, const Point &b) {
  const int n = std::max(1, static_cast<int>(std::ceil(distance_cost(a, b) / (0.25 * g.res))));
  for (int i = 0; i <= n; ++i) {
    const double s = static_cast<double>(i) / n;
    int cx, cy;
    if (!world_to_cell(g, {a.x + s * (b.x - a.x), a.y + s * (b.y - a.y)}, cx, cy)) return false;
    if (blocked[cy * g.w + cx]) return false;
  }
  return true;
}

/// Waypoints for the controller, which drives straight from one waypoint to the next. Points of
/// `path` are dropped only while the segment between the kept points stays out of `blocked` and
/// is at most `max_spacing` long, so the inflation margin A* kept is kept on the road as well.
/// path[0] (the robot itself) is not returned; the last point always is.
inline std::vector<Point> smooth_waypoints(const Grid &g, const std::vector<uint8_t> &blocked,
                                           const std::vector<Point> &path, double max_spacing) {
  std::vector<Point> out;
  if (path.size() < 2) { if (!path.empty()) out.push_back(path.back()); return out; }
  size_t anchor = 0;
  while (anchor + 1 < path.size()) {
    size_t next = anchor + 1;   // neighbouring path points are always connected
    for (size_t j = anchor + 2; j < path.size(); ++j) {
      if (distance_cost(path[anchor], path[j]) > max_spacing ||
          !segment_free(g, blocked, path[anchor], path[j])) break;
      next = j;
    }
    out.push_back(path[next]);
    anchor = next;
  }
  return out;
}

struct PathPlan {
  std::vector<Point> waypoints;  // for GoTo: robot position excluded, ends at the stop point
  double cost;                   // length of start -> waypoints as driven, metres (the bid)
};

/// Shortest path from `start` to a point `standoff` metres from `target`. The stop point lies on
/// the robot's own path, so a target right behind a board is approached from the side the robot
/// can reach, not through the board. nullopt if no such point is reachable or start/target are
/// off the map. max_spacing: longest straight segment between waypoints, metres.
inline std::optional<PathPlan> plan_to_standoff(const Grid &g, const Point &start, const Point &target,
                                                double standoff, double inflate_m, double max_spacing) {
  int sx, sy, tx, ty;
  if (g.w <= 0 || g.h <= 0) return std::nullopt;
  if (!world_to_cell(g, start, sx, sy) || !world_to_cell(g, target, tx, ty)) return std::nullopt;
  if (distance_cost(start, target) <= standoff) return PathPlan{{start}, 0.0};

  const auto blocked = planning_mask(g, start, inflate_m);
  auto near = [&](int x, int y) { return distance_cost(cell_to_world(g, x, y), target) <= standoff; };
  auto h = [&](int x, int y) {
    return std::max(0.0, distance_cost(cell_to_world(g, x, y), target) - standoff) / g.res;
  };
  auto cells = detail::astar(g, blocked, sx, sy, near, h);
  if (!cells) return std::nullopt;

  std::vector<Point> path{start};
  for (size_t i = 1; i < cells->size(); ++i)
    path.push_back(cell_to_world(g, (*cells)[i] % g.w, (*cells)[i] / g.w));
  if (path.size() == 1) {
    path.push_back(approach_point(start, target, standoff));   // start cell already counts as near
  } else {
    // Move the last point from its cell centre to exactly `standoff` from the target, on the last
    // step a->b (|a - target| > standoff >= |b - target|).
    const Point a = path[path.size() - 2], b = path.back();
    const double dx = b.x - a.x, dy = b.y - a.y, fx = a.x - target.x, fy = a.y - target.y;
    const double A = dx * dx + dy * dy, B = 2 * (fx * dx + fy * dy),
                 C = fx * fx + fy * fy - standoff * standoff;
    const double s = std::clamp((-B - std::sqrt(std::max(0.0, B * B - 4 * A * C))) / (2 * A), 0.0, 1.0);
    path.back() = {a.x + s * dx, a.y + s * dy};
  }

  PathPlan plan;
  plan.waypoints = smooth_waypoints(g, blocked, path, max_spacing);
  std::vector<Point> driven{start};
  driven.insert(driven.end(), plan.waypoints.begin(), plan.waypoints.end());
  plan.cost = path_length(driven);
  return plan;
}

}  // namespace coop_control
