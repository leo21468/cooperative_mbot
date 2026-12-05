#!/usr/bin/env python3
"""coop_viz.py (owner: A) - draw both robots and the auction as markers for Foxglove/RViz.

Subscribes  /coop/robot_status  coop_interfaces/RobotStatus      (every robot, map frame)
            /coop/targets       coop_interfaces/TargetObservation
            /coop/bids          coop_interfaces/TaskBid
            /coop/assignments   coop_interfaces/TaskAssignment
Publishes   /coop/markers       visualization_msgs/MarkerArray   (frame `frame`, default "map")

Uses only the /coop/* topics, so the same node works in sim.launch.py and on the real
robots (where it shows both robots on robot 1's map).

Drawn per robot: disc + heading arrow + trail + label "R1 MOVING T3".
Drawn per target: sphere (grey = bidding, robot colour = assigned, green = done,
red = failed) + label with the bids, and a line from the assigned robot to the target.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from coop_interfaces.msg import RobotStatus, TargetObservation, TaskAssignment, TaskBid

STATE_NAMES = {RobotStatus.IDLE: 'IDLE', RobotStatus.MOVING: 'MOVING',
               RobotStatus.REACHED: 'REACHED', RobotStatus.FAILED: 'FAILED'}
ROBOT_COLOURS = [(0.20, 0.45, 0.95), (0.95, 0.50, 0.10), (0.60, 0.30, 0.85), (0.10, 0.70, 0.70)]
GREY, GREEN, RED, WHITE = (0.6, 0.6, 0.6), (0.15, 0.75, 0.30), (0.90, 0.20, 0.20), (1.0, 1.0, 1.0)


def colour_of(robot_id):
    return ROBOT_COLOURS[(robot_id - 1) % len(ROBOT_COLOURS)]


class CoopViz(Node):
    def __init__(self):
        super().__init__('coop_viz')
        self.frame = self.declare_parameter('frame', 'map').value
        self.trail_len = self.declare_parameter('trail_length', 300).value

        self.robots = {}    # id -> RobotStatus
        self.trails = {}    # id -> [(x, y)]
        self.targets = {}   # id -> dict(x, y, bids{robot: cost}, winner, state)

        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(RobotStatus, '/coop/robot_status', self.on_status, 50)
        self.create_subscription(TargetObservation, '/coop/targets', self.on_target, latched)
        self.create_subscription(TaskBid, '/coop/bids', self.on_bid, 50)
        self.create_subscription(TaskAssignment, '/coop/assignments', self.on_assign, latched)
        self.pub = self.create_publisher(MarkerArray, '/coop/markers', 10)
        self.create_timer(0.2, self.publish)
        self.get_logger().info(f'coop_viz ready: markers on /coop/markers in frame "{self.frame}"')

    # ---------- inputs ----------
    def on_status(self, s):
        self.robots[s.robot_id] = s
        trail = self.trails.setdefault(s.robot_id, [])
        if not trail or math.hypot(s.x - trail[-1][0], s.y - trail[-1][1]) > 0.01:
            trail.append((s.x, s.y))
            del trail[:-self.trail_len]
        t = self.targets.get(s.target_id)
        if t and t['winner'] == s.robot_id:
            if s.state == RobotStatus.REACHED:
                t['state'] = 'done'
            elif s.state == RobotStatus.FAILED:
                t['state'] = 'failed'

    def on_target(self, m):
        t = self.targets.setdefault(m.target_id, {'bids': {}, 'winner': 0})
        t.update(x=m.x, y=m.y, state='bidding', winner=0)   # (re)broadcast = new auction round
        t['bids'] = {}

    def on_bid(self, b):
        t = self.targets.get(b.target_id)
        if t:
            t['bids'][b.robot_id] = b.cost

    def on_assign(self, a):
        t = self.targets.setdefault(a.target_id, {'x': a.x, 'y': a.y, 'bids': {}})
        t.update(winner=a.robot_id, state='assigned')

    # ---------- markers ----------
    def marker(self, ns, mid, mtype, colour, alpha=1.0):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = colour
        m.color.a = alpha
        return m

    def text(self, ns, mid, x, y, z, label, colour=WHITE, size=0.09):
        m = self.marker(ns, mid, Marker.TEXT_VIEW_FACING, colour)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.scale.z = size
        m.text = label
        return m

    def publish(self):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        for rid, s in self.robots.items():
            c = colour_of(rid)
            body = self.marker('robot_body', rid, Marker.CYLINDER, c, 0.85)
            body.pose.position.x, body.pose.position.y, body.pose.position.z = s.x, s.y, 0.04
            body.scale.x = body.scale.y = 0.20   # MBot diameter ~0.2 m
            body.scale.z = 0.08
            arr.markers.append(body)

            arrow = self.marker('robot_heading', rid, Marker.ARROW, WHITE)
            arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = s.x, s.y, 0.09
            arrow.pose.orientation.z = math.sin(s.theta / 2)
            arrow.pose.orientation.w = math.cos(s.theta / 2)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.16, 0.03, 0.03
            arr.markers.append(arrow)

            trail = self.trails.get(rid, [])
            if len(trail) > 1:
                line = self.marker('robot_trail', rid, Marker.LINE_STRIP, c, 0.6)
                line.scale.x = 0.015
                line.points = [Point(x=x, y=y, z=0.005) for x, y in trail]
                arr.markers.append(line)

            label = f'R{rid} {STATE_NAMES.get(s.state, "?")}'
            if s.state == RobotStatus.MOVING:
                label += f' T{s.target_id}'
            if not s.localized:
                label += ' (not localized)'
            arr.markers.append(self.text('robot_label', rid, s.x, s.y, 0.28, label, c))

        for tid, t in self.targets.items():
            if 'x' not in t:
                continue
            state, winner = t.get('state', 'bidding'), t.get('winner', 0)
            colour = {'done': GREEN, 'failed': RED}.get(
                state, colour_of(winner) if winner else GREY)
            ball = self.marker('target', tid, Marker.SPHERE, colour, 0.9)
            ball.pose.position.x, ball.pose.position.y, ball.pose.position.z = t['x'], t['y'], 0.06
            ball.scale.x = ball.scale.y = ball.scale.z = 0.12
            arr.markers.append(ball)

            bids = '  '.join(f'R{r}:{c:.2f}' for r, c in sorted(t['bids'].items()))
            head = f'T{tid} ' + {'bidding': 'bidding', 'assigned': f'-> R{winner}',
                                 'done': f'DONE by R{winner}', 'failed': f'FAILED (R{winner})'}[state]
            arr.markers.append(self.text('target_label', tid, t['x'], t['y'], 0.30,
                                         head + (f'\n{bids}' if bids else ''), colour))

            r = self.robots.get(winner)
            if state == 'assigned' and r is not None:
                link = self.marker('assignment', tid, Marker.LINE_LIST, colour_of(winner), 0.8)
                link.scale.x = 0.02
                link.points = [Point(x=r.x, y=r.y, z=0.02), Point(x=t['x'], y=t['y'], z=0.02)]
                arr.markers.append(link)

        self.pub.publish(arr)


def main():
    rclpy.init()
    node = CoopViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
