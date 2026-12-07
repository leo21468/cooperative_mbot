#!/usr/bin/env python3
"""localize_wander.py (owner: A) - help AMCL global localization converge with small moves.

Spinning in place shows AMCL the same view, so in a symmetric arena several guesses can stay
equally good. This node alternates spins with short straight moves inside a small circle
around where the robot was put:

  spin one turn -> converged? -> move `step` m in a free direction -> spin half a turn -> ...

Free directions come from the live /scan only (the robot is not localized yet, so the map
cannot be used): the corridor of the robot's width along the direction must be clear for
`step` + `clearance`, and the robot never leaves `max_radius` around its start (odometry).
It moves sideways and diagonally without turning (omni base), at `speed` (the wheels need
>= 0.15 m/s). During a move it stops when anything comes within `clearance`.

Converged: AMCL's particle spread under `max_std_xy` (m) and `max_std_yaw` (rad), after at
least one full turn. Exit code 0 = converged, 1 = gave up after `timeout` s, 2 = no data.
Run it after /reinitialize_global_localization (coop.sh --global does both).
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return 2.0 * math.atan2(q.z, q.w)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Wander(Node):
    def __init__(self):
        super().__init__('localize_wander')
        p = self.declare_parameter
        self.spin_w = p('spin_speed', 0.6).value         # rad/s; raised if the robot does not turn
        self.speed = p('speed', 0.16).value              # m/s for straight moves
        self.step = p('step', 0.20).value                # m per move
        self.max_radius = p('max_radius', 0.30).value    # m from the start position
        self.clear = p('clearance', 0.20).value          # m kept free in front of the robot centre
        self.half_width = p('half_width', 0.14).value    # m, robot radius 0.10 + margin
        # AMCL's spread levels off around 0.15 m here: every move adds odometry noise about as
        # fast as the new view removes it, so do not demand less, and stop as soon as it is met.
        self.max_std_xy = p('max_std_xy', 0.20).value
        self.max_std_yaw = p('max_std_yaw', 0.30).value
        self.plateau_xy = p('plateau_std_xy', 0.25).value    # also accept 3 checks in a row under
        self.plateau_yaw = p('plateau_std_yaw', 0.40).value  # these that no longer improve
        self.history = []                                     # spread after each spin
        self.looked_around = False                            # no early stop before one full turn
        self.timeout = p('timeout', 120.0).value

        self.odom = self.scan = self.amcl = None
        self.lidar = None                                # (x, y, yaw) of the lidar in base_link
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.t_start = time.time()
        self.t_start_ros = self.get_clock().now().nanoseconds

    def on_amcl(self, m):
        # /amcl_pose is latched: ignore a pose from before this run (e.g. an old converged one).
        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        if stamp >= self.t_start_ros - 500_000_000:
            self.amcl = m

    # ---------------------------------------------------------------- helpers
    def wait(self, sec):
        end = time.time() + sec
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def pose(self):
        o = self.odom.pose.pose
        return o.position.x, o.position.y, yaw_of(o.orientation)

    def send(self, vx=0.0, vy=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = vx, vy, w
        self.cmd.publish(t)

    def stop(self):
        for _ in range(3):
            self.send()
            self.wait(0.05)

    def std(self):
        if self.amcl is None:
            return None
        c = self.amcl.pose.covariance
        return math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.sqrt(max(c[35], 0))

    def converged(self):
        s = self.std()
        if s is None or not self.looked_around:
            return False
        if max(s[0], s[1]) < self.max_std_xy and s[2] < self.max_std_yaw:
            return True
        h = self.history[-3:]
        return (len(h) == 3 and all(a < self.plateau_xy and b < self.plateau_yaw for a, b in h)
                and h[0][0] - h[-1][0] < 0.02)          # not getting better by moving more

    def report(self, tag=''):
        s = self.std()
        if s is None:
            return
        p = self.amcl.pose.pose
        print(f'  AMCL x={p.position.x:6.2f} y={p.position.y:6.2f} theta={yaw_of(p.orientation):6.2f}'
              f'   spread {s[0]:.2f} m, {s[1]:.2f} m, {s[2]:.2f} rad  {tag}', flush=True)

    def out_of_time(self):
        return time.time() - self.t_start > self.timeout

    def lidar_pose(self):
        if self.lidar is None and self.scan is not None:
            try:
                t = self.tf.lookup_transform('base_link', self.scan.header.frame_id, rclpy.time.Time())
                self.lidar = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
            except Exception:                            # noqa: BLE001 - TF not there yet
                pass
        return self.lidar

    def free_distance(self, direction):
        """Free length (m, from the robot centre) of the robot-wide corridor along `direction`
        (rad, base_link frame), from the latest scan. Beams that return nothing close to that
        direction count as blocked: the lidar cannot see closer than range_min."""
        s, lp = self.scan, self.lidar_pose()
        if s is None or lp is None:
            return 0.0
        lx, ly, lyaw = lp
        c, sn = math.cos(direction), math.sin(direction)
        best, blind, near = 10.0, 0, 0
        for i, r in enumerate(s.ranges):
            a = lyaw + s.angle_min + i * s.angle_increment
            if abs(wrap(a - direction)) < math.radians(25):
                near += 1
                if not (s.range_min < r < s.range_max) or math.isinf(r) or math.isnan(r):
                    blind += 1
                    continue
            elif not (s.range_min < r < s.range_max):
                continue
            x, y = lx + r * math.cos(a), ly + r * math.sin(a)
            along, side = x * c + y * sn, -x * sn + y * c
            if along > 0 and abs(side) < self.half_width:
                best = min(best, along)
        if near and blind > 0.3 * near:
            return 0.0
        return best

    # ---------------------------------------------------------------- motions
    def spin(self, angle):
        turned, last, t_check, w = 0.0, self.pose()[2], time.time(), self.spin_w
        while turned < angle and rclpy.ok():
            self.send(w=w)
            self.wait(0.1)
            yaw = self.pose()[2]
            turned += abs(wrap(yaw - last))
            last = yaw
            if time.time() - t_check > 4.0:              # stalled? spin faster
                if turned < 0.3 and w < 1.5:
                    w = min(1.5, w + 0.3)
                    self.spin_w = w
                    print(f'  not turning, spinning faster ({w:.1f} rad/s)', flush=True)
                t_check = time.time()
            if self.out_of_time() or self.converged():
                break
        self.stop()
        s = self.std()
        if s is not None:
            self.history.append((max(s[0], s[1]), s[2]))
        self.report(f'(turned {turned:.1f} rad)')
        return turned

    def move(self, start, visited):
        """One straight step in the best free direction that stays near the start."""
        x, y, yaw = self.pose()
        if self.lidar_pose() is None:
            print(f'  no TF base_link -> {self.scan.header.frame_id} (is the bringup running?); '
                  'not moving, spinning only', flush=True)
            return False
        best = None
        for k in range(12):
            d_odom = k * math.pi / 6
            ex, ey = x + self.step * math.cos(d_odom), y + self.step * math.sin(d_odom)
            if math.hypot(ex - start[0], ey - start[1]) > self.max_radius:
                continue
            free = self.free_distance(wrap(d_odom - yaw))
            if free < self.step + self.clear:
                continue
            novelty = min(math.hypot(ex - vx, ey - vy) for vx, vy in visited)   # prefer new viewpoints
            score = novelty + 0.1 * min(free, 1.5)
            if best is None or score > best[0]:
                best = (score, d_odom, ex, ey)
        if best is None:
            print('  no free direction within the allowed circle; spinning only', flush=True)
            return False
        _, d_odom, ex, ey = best
        print(f'  moving {self.step:.2f} m towards {math.degrees(d_odom):.0f} deg (odom)', flush=True)
        while rclpy.ok() and not self.out_of_time():
            x, y, yaw = self.pose()
            left = math.hypot(ex - x, ey - y)
            if left < 0.02 or self.converged():
                break
            d_base = wrap(d_odom - yaw)
            if self.free_distance(d_base) < self.clear:
                print('  something ahead, stopping this move', flush=True)
                break
            v = self.speed                               # wheels stall below ~0.15 m/s
            self.send(v * math.cos(d_base), v * math.sin(d_base))
            self.wait(0.05)
        self.stop()
        visited.append(self.pose()[:2])
        return True

    # ---------------------------------------------------------------- main loop
    def run(self):
        t = time.time()
        while (self.odom is None or self.scan is None) and time.time() - t < 10:
            self.wait(0.1)
        if self.odom is None or self.scan is None:
            print('no /odom or /scan', flush=True)
            return 2
        self.wait(0.5)
        self.lidar_pose()
        start = self.pose()[:2]
        visited = [start]
        self.spin(2 * math.pi)                           # first a full look around
        self.looked_around = True
        while rclpy.ok() and not self.converged() and not self.out_of_time():
            self.move(start, visited)
            self.wait(0.5)                               # let AMCL take the new view in
            if self.converged():
                break
            self.spin(math.pi)
        self.stop()
        if self.converged():
            self.report('CONVERGED')
            return 0
        self.report('not converged')
        return 1


def main():
    rclpy.init()
    node = Wander()
    code = 2
    try:
        code = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
