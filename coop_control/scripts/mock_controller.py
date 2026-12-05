#!/usr/bin/env python3
"""mock_controller.py (owner: B) - stand-in for A's waypoint_controller.

Serves go_to, "teleports" toward the goal over travel_time seconds and reports
IDLE -> MOVING -> REACHED on `status`. Lets B test bidder + auctioneer before
the real controller exists. Parameters: robot_id, start_x, start_y, travel_time.
"""
import rclpy
from rclpy.node import Node
from coop_interfaces.msg import RobotStatus
from coop_interfaces.srv import GoTo


class MockController(Node):
    def __init__(self):
        super().__init__('mock_controller')
        self.rid = self.declare_parameter('robot_id', 1).value
        self.x = float(self.declare_parameter('start_x', 0.0).value)
        self.y = float(self.declare_parameter('start_y', 0.0).value)
        self.travel = float(self.declare_parameter('travel_time', 3.0).value)
        self.state = RobotStatus.IDLE
        self.tid = 0
        self.goal = None
        self.t0 = None
        self.pub = self.create_publisher(RobotStatus, 'status', 10)
        self.create_service(GoTo, 'go_to', self.goto_cb)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f'mock controller robot {self.rid} at ({self.x}, {self.y})')

    def goto_cb(self, req, res):
        if not req.path:
            res.accepted = False
            res.message = 'empty path'
            return res
        self.goal = (req.path[-1].x, req.path[-1].y)
        self.tid = req.target_id
        self.state = RobotStatus.MOVING
        self.t0 = self.get_clock().now()
        res.accepted = True
        res.message = 'mock accepted'
        pts = ' '.join(f'({w.x:.2f},{w.y:.2f})' for w in req.path)
        self.get_logger().info(f'robot {self.rid} mock-driving to {self.goal}, path: {pts}')
        return res

    def tick(self):
        if self.state == RobotStatus.MOVING:
            dt = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
            if dt >= self.travel:
                self.x, self.y = self.goal
                self.state = RobotStatus.REACHED
                self.get_logger().info(f'robot {self.rid} REACHED target {self.tid}')
        s = RobotStatus()
        s.robot_id = self.rid
        s.state = self.state
        s.target_id = self.tid
        s.localized = True
        s.x, s.y = self.x, self.y
        self.pub.publish(s)


def main():
    rclpy.init()
    n = MockController()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
