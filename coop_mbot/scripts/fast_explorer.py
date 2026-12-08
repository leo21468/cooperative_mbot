#!/usr/bin/env python3
"""fast_explorer.py (owner: A) - automatic mapping: frontier exploration driven by our own
waypoint_controller (no Nav2).

Loop, re-run every time slam_toolbox publishes /map (1 Hz):
  1. Coarsen SLAM's 1 cm map to `cell` (5 cm) with numpy (block min/max, ~25x fewer cells).
  2. Free space more than `inflation` from any wall is drivable; cells closer to a wall than
     `wall_margin` cost extra, so paths stay in the middle of corridors.
  3. One Dijkstra from the robot (scipy csgraph) gives the path cost to every drivable cell.
  4. Frontiers = known-free cells next to unknown cells, grouped into clusters (8-connected).
     Each cluster big enough is scored  path_cost - size_gain * cluster_size;  lowest wins.
     Goals that failed before are skipped.
  5. The path is shortened to a few line-of-sight waypoints and sent to /robot<N>/go_to.
While driving, the goal is dropped as soon as SLAM has seen behind it (it is no longer a
frontier) or the path got blocked, and the next frontier is chosen right away: the lidar
sees ~3 m, so most frontiers are mapped long before the robot gets there.
When no frontier is left, it drives back near the start (0, 0), with full clearance, and says so.
If the robot makes no progress for `stuck_time` s it is stopped (its path is replaced by
'stay here') and that goal is skipped.

Same idea as the course's frontier exploration: cluster frontier cells, take a point in the
middle of each cluster, drop the ones a robot cannot stand at without hitting a wall, drive
the shortest collision-free path to the nearest one, repeat until no frontier is left. Here
the "nearest" is by path length (one Dijkstra gives all of them at once, which equals running
A* to each), big clusters are split into ~0.6 m pieces, and bigger pieces get a small bonus
(`size_gain`, 0 = strictly nearest).

  ros2 launch coop_mbot fast_explore.launch.py
"""
import math
import os

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker
from coop_interfaces.msg import RobotStatus, Waypoint
from coop_interfaces.srv import GoTo

from map_share import write_map   # installed next to this script

UNKNOWN, FREE, OCC = 0, 1, 2
NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


# ---------------------------------------------------------------- pure planning functions
def coarsen(data, width, height, factor):
    """SLAM grid (-1 unknown, 0..100) -> coarse grid of UNKNOWN/FREE/OCC.
    A coarse cell is OCC if any fine cell is occupied, FREE if at least half is known free."""
    g = np.asarray(data, dtype=np.int16).reshape(height, width)
    h, w = height // factor, width // factor
    g = g[:h * factor, :w * factor].reshape(h, factor, w, factor)
    occ = (g >= 50).any(axis=(1, 3))
    free = ((g >= 0) & (g < 50)).sum(axis=(1, 3)) >= (factor * factor) / 2
    out = np.full((h, w), UNKNOWN, dtype=np.int8)
    out[free] = FREE
    out[occ] = OCC
    return out


def cost_field(grid, cell, inflation, wall_margin, wall_weight):
    """Drivable mask and per-cell step cost multiplier (1 in open space, higher near walls)."""
    dist = ndimage.distance_transform_edt(grid != OCC) * cell     # metres to nearest wall
    drivable = (grid == FREE) & (dist > inflation)
    near = np.clip((wall_margin - dist) / max(wall_margin - inflation, 1e-6), 0.0, 1.0)
    return drivable, 1.0 + wall_weight * near


def shortest_paths(drivable, mult, start):
    """Dijkstra from `start` (row, col) over 8-connected drivable cells.
    Returns (dist array in cells-length units, predecessor array, index map)."""
    h, w = drivable.shape
    idx = -np.ones((h, w), dtype=np.int64)
    rr, cc = np.nonzero(drivable)
    idx[rr, cc] = np.arange(rr.size)
    rows, cols, wts = [], [], []
    for dr, dc in NEIGHBOURS:
        r2, c2 = rr + dr, cc + dc
        ok = (r2 >= 0) & (r2 < h) & (c2 >= 0) & (c2 < w)
        a_r, a_c, b_r, b_c = rr[ok], cc[ok], r2[ok], c2[ok]
        ok2 = drivable[b_r, b_c]
        a_r, a_c, b_r, b_c = a_r[ok2], a_c[ok2], b_r[ok2], b_c[ok2]
        step = math.hypot(dr, dc)
        rows.append(idx[a_r, a_c])
        cols.append(idx[b_r, b_c])
        wts.append(step * 0.5 * (mult[a_r, a_c] + mult[b_r, b_c]))
    n = rr.size
    graph = coo_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))),
                       shape=(n, n)).tocsr()
    dist, pred = dijkstra(graph, indices=idx[start], return_predecessors=True)
    full = np.full((h, w), np.inf)
    full[rr, cc] = dist
    return full, pred, idx, (rr, cc)


def nearest_drivable(drivable, cell_rc, max_cells):
    """Closest drivable cell to cell_rc within max_cells (the robot may start inside the margin)."""
    r0, c0 = cell_rc
    h, w = drivable.shape
    if 0 <= r0 < h and 0 <= c0 < w and drivable[r0, c0]:
        return cell_rc
    best, best_d = None, None
    for r in range(max(0, r0 - max_cells), min(h, r0 + max_cells + 1)):
        for c in range(max(0, c0 - max_cells), min(w, c0 + max_cells + 1)):
            if drivable[r, c]:
                d = (r - r0) ** 2 + (c - c0) ** 2
                if best_d is None or d < best_d:
                    best, best_d = (r, c), d
    return best


def frontier_clusters(grid, min_cells):
    """Known-free cells touching unknown cells, grouped 8-connected; list of (rows, cols)."""
    unknown_nb = ndimage.binary_dilation(grid == UNKNOWN, structure=np.ones((3, 3), bool))
    frontier = (grid == FREE) & unknown_nb
    labels, n = ndimage.label(frontier, structure=np.ones((3, 3), bool))
    out = []
    for k in range(1, n + 1):
        r, c = np.nonzero(labels == k)
        if r.size >= min_cells:
            out.append((r, c))
    return out


def line_clear(drivable, mult, a, b, max_mult):
    """True if the straight segment a->b (row, col) stays on drivable cells that are no closer to
    a wall than the planned path was (cost multiplier <= max_mult)."""
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) * 2 + 1
    for t in np.linspace(0.0, 1.0, n):
        r = int(round(a[0] + (b[0] - a[0]) * t))
        c = int(round(a[1] + (b[1] - a[1]) * t))
        if not drivable[r, c] or mult[r, c] > max_mult:
            return False
    return True


def simplify(path, drivable, mult, max_seg_cells):
    """Keep only the waypoints needed for straight, drivable, not-too-long segments. A shortcut
    is only taken if it stays as far from walls as the path cells it replaces, so cutting a
    corner never brings the robot closer to a wall than the planner chose to."""
    if len(path) <= 2:
        return path[1:]
    costs = [mult[r, c] for r, c in path]
    out, i = [], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and (j - i > max_seg_cells or
                             not line_clear(drivable, mult, path[i], path[j], max(costs[i:j + 1]) + 1e-6)):
            j -= 1
        out.append(path[j])
        i = j
    return out


# ---------------------------------------------------------------- node
class FastExplorer(Node):
    def __init__(self):
        super().__init__('fast_explorer')
        p = self.declare_parameter
        self.rid = p('robot_id', 1).value
        self.cell = p('cell', 0.05).value                 # m, planning resolution
        self.inflation = p('inflation', 0.20).value       # m, robot 0.10 + 0.10 clearance
        self.fallback_inflation = p('fallback_inflation', 0.16).value  # only if nothing is reachable
        self.wall_margin = p('wall_margin', 0.45).value   # m, extra cost closer than this
        self.wall_weight = p('wall_weight', 3.0).value
        self.min_cluster = p('min_cluster_cells', 4).value
        self.size_gain = p('size_gain', 0.02).value       # m of path traded per frontier cell
        self.blacklist_r = p('blacklist_radius', 0.30).value
        self.stuck_time = p('stuck_time', 8.0).value      # s without 5 cm progress -> give up goal
        self.return_home = p('return_home', True).value
        self.done_after = p('empty_updates_to_finish', 3).value  # map updates with no frontier, robot stopped
        self.map_path = p('map_path', '~/maps/arena').value  # saved here when done ('' = don't save)

        self.status = None
        self.goal = None           # (x, y) in map frame, or None
        self.frontier_xy = None    # the frontier point the current goal looks at
        self.empty_updates = 0
        self.going_home = False
        self.done = False
        self.blacklist = []
        self.next_id = 1000        # go_to ids, kept clear of the auction's
        self.current_id = None
        self.progress = (None, None)
        self.busy_planning = False
        self.last_map = None
        self.saved = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(RobotStatus, f'/robot{self.rid}/status', self.on_status, 10)
        self.goto = self.create_client(GoTo, f'/robot{self.rid}/go_to')
        self.path_pub = self.create_publisher(Path, '/explore/path', 1)
        self.goal_pub = self.create_publisher(Marker, '/explore/goal', 1)
        self.get_logger().info('fast_explorer ready; waiting for /map and a localized robot status')

    # ---------- inputs ----------
    def on_status(self, s):
        self.status = s
        if self.current_id is None or s.target_id != self.current_id:
            return
        if s.state == RobotStatus.REACHED:
            self.get_logger().info(f'reached goal {self.current_id}')
            # never pick the same spot twice, even if a little unknown is left behind it
            self.drop_goal(blacklist=not self.going_home)
            if self.going_home:
                self.going_home = False
                self.get_logger().info('back at the start')
                self.finish()
        elif s.state == RobotStatus.FAILED:
            self.get_logger().warn(f'goal {self.current_id} FAILED, skipping that frontier')
            self.drop_goal(blacklist=True)
        elif s.state == RobotStatus.MOVING:
            last_xy, last_t = self.progress
            now = self.get_clock().now().nanoseconds * 1e-9
            if last_xy is None or math.hypot(s.x - last_xy[0], s.y - last_xy[1]) > 0.05:
                self.progress = ((s.x, s.y), now)
            elif now - last_t > self.stuck_time:
                self.stop_robot()
                if self.going_home:
                    self.going_home = False
                    self.get_logger().warn(f'stuck for {self.stuck_time:.0f} s on the way home, stopped')
                    self.drop_goal(blacklist=False)
                    self.finish()
                else:
                    self.get_logger().warn(f'stuck for {self.stuck_time:.0f} s, stopped; skipping that frontier')
                    self.drop_goal(blacklist=True)

    def drop_goal(self, blacklist):
        if blacklist and self.goal is not None:
            self.blacklist.append(self.goal)
        self.goal, self.frontier_xy, self.current_id, self.progress = None, None, None, (None, None)

    def stop_robot(self):
        """Replace the controller's path with 'stay where you are' (it has no cancel)."""
        if self.status is None or not self.goto.service_is_ready():
            return
        req = GoTo.Request()
        req.target_id = self.next_id
        self.next_id += 1
        w = Waypoint()
        w.x, w.y, w.theta = self.status.x, self.status.y, self.status.theta
        req.path.append(w)
        self.goto.call_async(req)

    def finish(self):
        """Exploration is over: save the latest map once (map_share.py send picks it up)."""
        if self.saved:
            return
        self.saved = True
        if not self.map_path or self.last_map is None:
            self.get_logger().info('done. Save the map now:  ros2 run coop_mbot save_map.sh arena')
            return
        try:
            out = write_map(self.last_map, self.map_path)
            self.get_logger().info(f'done. Map saved to {out}')
            if self.status is not None:
                # Where the robot stopped, in the map frame: AMCL's start pose for the auction
                # (coop.sh reads it). Written after the map, so a fresh .pose means a fresh map too.
                pose = os.path.expanduser(self.map_path) + '.pose'
                with open(pose, 'w') as f:
                    f.write(f'{self.status.x:.3f} {self.status.y:.3f} {self.status.theta:.3f}\n')
                self.get_logger().info(f'final pose {self.status.x:.2f} {self.status.y:.2f} '
                                       f'{self.status.theta:.2f} saved to {pose}')
        except OSError as e:
            self.get_logger().error(f'could not save the map ({e}); run: ros2 run coop_mbot save_map.sh arena')

    def on_map(self, m):
        self.last_map = m
        if self.busy_planning or self.done and not self.going_home:
            return
        if self.status is None or not self.status.localized:
            self.get_logger().info('waiting for a localized robot status', throttle_duration_sec=5.0)
            return
        self.busy_planning = True
        try:
            self.plan(m)
        except Exception as e:  # noqa: BLE001 - keep exploring on a bad map update
            self.get_logger().error(f'planning failed: {e}')
        finally:
            self.busy_planning = False

    # ---------- planning ----------
    def plan(self, m):
        res = m.info.resolution
        factor = max(1, int(round(self.cell / res)))
        cell = res * factor
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        grid = coarsen(m.data, m.info.width, m.info.height, factor)
        to_rc = lambda x, y: (int((y - oy) / cell), int((x - ox) / cell))   # noqa: E731
        to_xy = lambda rc: (ox + (rc[1] + 0.5) * cell, oy + (rc[0] + 0.5) * cell)  # noqa: E731

        robot_rc = to_rc(self.status.x, self.status.y)
        for infl in (self.inflation, self.fallback_inflation):
            drivable, mult = cost_field(grid, cell, infl, self.wall_margin, self.wall_weight)
            start = nearest_drivable(drivable, robot_rc, int(0.3 / cell))
            if start is None:
                continue
            dist, pred, idx, (rr, cc) = shortest_paths(drivable, mult, start)
            target = self.choose_frontier(grid, dist, cell, to_xy)
            if target is not None or infl == self.fallback_inflation:
                break
        if start is None:
            self.get_logger().warn('robot is not near any drivable cell yet (map still empty?)',
                                   throttle_duration_sec=5.0)
            return
        if target is not None and infl != self.inflation:
            self.get_logger().info(f'nothing reachable with {self.inflation:.2f} m clearance, '
                                   f'using {infl:.2f} m for this goal')

        moving = self.current_id is not None
        if moving and self.goal is not None and not self.going_home:
            # keep the current goal while it is still a frontier and still reachable
            g = to_rc(*self.goal)
            still_frontier = self.is_frontier(grid, to_rc(*self.frontier_xy), int(0.15 / cell) + 1)
            reachable = self.in_grid(grid, g) and bool(np.isfinite(dist[g]))
            if still_frontier and reachable:
                return
            self.get_logger().info('current goal ' + ('mapped already' if reachable else 'blocked')
                                   + ', choosing the next one')
            self.drop_goal(blacklist=not reachable)
            target = self.choose_frontier(grid, dist, cell, to_xy)
        if self.going_home and moving:
            return

        if target is None:
            # only finish when the robot is stopped and several map updates agree
            if self.status.state == RobotStatus.MOVING:
                return
            self.empty_updates += 1
            if self.empty_updates < self.done_after:
                return
            if not self.done:
                self.done = True
                self.get_logger().info('no reachable frontiers left: exploration complete')
                if self.return_home and self.go_home(grid, cell, robot_rc, to_rc, to_xy):
                    return
                self.finish()
            return
        self.empty_updates = 0
        goal_rc, size, frontier_rc = target
        self.goal = to_xy(goal_rc)
        self.frontier_xy = to_xy(frontier_rc)
        self.get_logger().info(f'frontier ({self.goal[0]:.2f}, {self.goal[1]:.2f}), '
                               f'{size} cells, path {dist[goal_rc] * cell:.2f} m')
        self.send_path(self.trace(pred, idx, start, goal_rc), drivable, mult, cell, to_xy, self.goal)

    def go_home(self, grid, cell, robot_rc, to_rc, to_xy):
        """Drive back near the start, always with the full clearance (never the fallback): the
        start spot may be right next to a wall. Returns False if there is no safe way home."""
        drivable, mult = cost_field(grid, cell, self.inflation, self.wall_margin, self.wall_weight)
        start = nearest_drivable(drivable, robot_rc, int(0.3 / cell))
        home = nearest_drivable(drivable, to_rc(0.0, 0.0), int(0.5 / cell))
        if start is None or home is None:
            self.get_logger().info('no safe spot near the start to return to; staying here')
            return False
        dist, pred, idx, _ = shortest_paths(drivable, mult, start)
        if not np.isfinite(dist[home]) or home == start:
            return False
        self.going_home = True
        hx, hy = to_xy(home)
        self.get_logger().info(f'driving back near the start ({hx:.2f}, {hy:.2f})')
        self.send_path(self.trace(pred, idx, start, home), drivable, mult, cell, to_xy, (hx, hy))
        return True

    @staticmethod
    def in_grid(grid, rc):
        return 0 <= rc[0] < grid.shape[0] and 0 <= rc[1] < grid.shape[1]

    def is_frontier(self, grid, rc, r):
        if not self.in_grid(grid, rc):
            return False
        win = grid[max(0, rc[0] - r):rc[0] + r + 1, max(0, rc[1] - r):rc[1] + r + 1]
        return bool((win == UNKNOWN).any())

    def choose_frontier(self, grid, dist, cell, to_xy):
        """Best frontier piece -> (goal cell, piece size, frontier cell) or None.
        Big clusters are cut into ~piece_m pieces; each piece's goal is the reachable cell closest
        to the piece's middle frontier cell (within `reach`), skipping blacklisted spots and spots
        right at the robot (those the lidar cannot resolve)."""
        best = None
        reach = int(round(0.35 / cell))     # a goal may sit up to 0.35 m back from the frontier
        piece = max(1, int(round(0.6 / cell)))
        rx, ry = self.status.x, self.status.y
        cand_all_r, cand_all_c = np.nonzero(np.isfinite(dist))
        if cand_all_r.size == 0:
            return None
        for r, c in frontier_clusters(grid, self.min_cluster):
            keys = (r // piece) * 100000 + (c // piece)
            for key in np.unique(keys):
                sel = keys == key
                pr, pc = r[sel], c[sel]
                if pr.size < self.min_cluster:
                    continue
                mr, mc = pr.mean(), pc.mean()
                k = int(np.argmin((pr - mr) ** 2 + (pc - mc) ** 2))
                fr, fc = int(pr[k]), int(pc[k])                 # middle frontier cell of the piece
                d2 = (cand_all_r - fr) ** 2 + (cand_all_c - fc) ** 2
                near = np.nonzero(d2 <= reach * reach)[0]
                for j in near[np.argsort(d2[near])]:             # closest to the frontier first
                    g = (int(cand_all_r[j]), int(cand_all_c[j]))
                    gx, gy = to_xy(g)
                    if math.hypot(gx - rx, gy - ry) < 0.3:
                        continue
                    if any(math.hypot(gx - bx, gy - by) < self.blacklist_r for bx, by in self.blacklist):
                        continue
                    score = dist[g] * cell - self.size_gain * pr.size
                    if best is None or score < best[0]:
                        best = (score, g, int(pr.size), (fr, fc))
                    break
        return None if best is None else (best[1], best[2], best[3])

    @staticmethod
    def trace(pred, idx, start, goal):
        h, w = idx.shape
        flat = idx.ravel()
        valid = np.nonzero(flat >= 0)[0]
        rc_of = dict(zip(flat[valid].tolist(), valid.tolist()))
        node, s = idx[goal], idx[start]
        out = []
        while node != s and node >= 0:
            pos = rc_of[int(node)]
            out.append((pos // w, pos % w))
            node = pred[node]
        out.append(tuple(start))
        return out[::-1]

    def send_path(self, cells, drivable, mult, cell, to_xy, goal_xy):
        wps_rc = simplify(cells, drivable, mult, int(1.0 / cell))
        if not wps_rc:
            return
        pts = [to_xy(rc) for rc in wps_rc]
        req = GoTo.Request()
        req.target_id = self.next_id
        prev = (self.status.x, self.status.y)
        for x, y in pts:
            w = Waypoint()
            w.x, w.y, w.theta = x, y, math.atan2(y - prev[1], x - prev[0])
            req.path.append(w)
            prev = (x, y)
        if not self.goto.service_is_ready():
            self.get_logger().error(f'/robot{self.rid}/go_to not available (waypoint_controller running?)',
                                    throttle_duration_sec=5.0)
            return
        self.current_id = self.next_id
        self.next_id += 1
        self.progress = (None, None)
        self.goto.call_async(req)
        self.publish_viz(pts, goal_xy)

    def publish_viz(self, pts, goal_xy):
        stamp = self.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id, path.header.stamp = 'map', stamp
        for x, y in [(self.status.x, self.status.y)] + pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)
        mk = Marker()
        mk.header = path.header
        mk.ns, mk.id, mk.type, mk.action = 'explore_goal', 0, Marker.SPHERE, Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = goal_xy[0], goal_xy[1], 0.05
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = 0.12
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.2, 0.8, 0.9
        self.goal_pub.publish(mk)


def keep_discovery_local():
    """Robot-local node: never discover the other robot (see waypoint_controller.cpp)."""
    if os.environ.get('COOP_ALLOW_REMOTE_DISCOVERY') == '1':
        return
    peers = os.environ.get('ROS_STATIC_PEERS', '')
    rng = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', '')
    if peers or rng != 'LOCALHOST':
        print(f"[fast_explorer] ignoring ROS_STATIC_PEERS='{peers}' / ROS_AUTOMATIC_DISCOVERY_RANGE='{rng}': "
              'using LOCALHOST so this stays on this robot', flush=True)
        os.environ.pop('ROS_STATIC_PEERS', None)
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'


def main():
    keep_discovery_local()
    rclpy.init()
    node = FastExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
