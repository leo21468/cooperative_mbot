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

/// 8-connected A* from start to goal. Returns the path in world coordinates
/// (start cell centre ... goal cell centre) or nullopt when unreachable / off-map.
inline std::optional<std::vector<Point>> grid_path(const Grid &g, const Point &start,
                                                   const Point &goal, double inflate_m) {
  int sx, sy, gx, gy;
  if (g.w <= 0 || g.h <= 0) return std::nullopt;
  if (!world_to_cell(g, start, sx, sy) || !world_to_cell(g, goal, gx, gy)) return std::nullopt;
  const auto blocked = inflate(g, inflate_m);
  const int N = g.w * g.h;
  auto id = [&](int x, int y) { return y * g.w + x; };
  if (blocked[id(gx, gy)]) return std::nullopt;   // goal inside an inflated wall

  std::vector<double> gcost(N, std::numeric_limits<double>::infinity());
  std::vector<int> parent(N, -1);
  std::vector<uint8_t> closed(N, 0);
  auto h = [&](int x, int y) {   // octile distance
    const double dx = std::abs(x - gx), dy = std::abs(y - gy);
    return (dx + dy) + (std::sqrt(2.0) - 2.0) * std::min(dx, dy);
  };
  using QI = std::pair<double, int>;
  std::priority_queue<QI, std::vector<QI>, std::greater<QI>> open;
  gcost[id(sx, sy)] = 0;
  open.push({h(sx, sy), id(sx, sy)});

  const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  bool found = false;
  while (!open.empty()) {
    const int cur = open.top().second; open.pop();
    if (closed[cur]) continue;
    closed[cur] = 1;
    if (cur == id(gx, gy)) { found = true; break; }
    const int cx = cur % g.w, cy = cur / g.w;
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
  if (!found) return std::nullopt;

  std::vector<Point> path;
  for (int c = id(gx, gy); c != -1; c = parent[c]) path.push_back(cell_to_world(g, c % g.w, c / g.w));
  std::reverse(path.begin(), path.end());
  return path;
}

/// Keep every `stride`-th point plus the last one (waypoints for the controller).
inline std::vector<Point> downsample(const std::vector<Point> &p, size_t stride) {
  std::vector<Point> out;
  if (p.empty()) return out;
  for (size_t i = 0; i < p.size(); i += std::max<size_t>(1, stride)) out.push_back(p[i]);
  if (out.back().x != p.back().x || out.back().y != p.back().y) out.push_back(p.back());
  return out;
}

}  // namespace coop_control
