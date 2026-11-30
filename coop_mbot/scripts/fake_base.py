#!/usr/bin/env python3
"""fake_base.py (owner: A) - a virtual MBot base for testing without hardware.

Subscribes  cmd_vel  geometry_msgs/Twist
Publishes   odom     nav_msgs/Odometry at 20 Hz (integrates cmd_vel, origin = start)

Run it in the robot's namespace and the waypoint_controller cannot tell it from a
real base. Optional `slip` parameter (<1.0) mimics the open-loop wheels under-running.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class FakeBase(Node):
    def __init__(self):
        super().__init__('fake_base')
        self.slip = self.declare_parameter('slip', 0.9).value
        self.x = self.y = self.th = 0.0
        self.vx = self.vy = self.wz = 0.0
        self.dt = 0.05
        self.create_subscription(Twist, 'cmd_vel', self.cmd_cb, 10)
        self.pub = self.create_publisher(Odometry, 'odom', 10)
        self.create_timer(self.dt, self.step)
        self.get_logger().info('fake base up')

    def cmd_cb(self, m: Twist):
        self.vx, self.vy, self.wz = m.linear.x, m.linear.y, m.angular.z

    def step(self):
        c, s = math.cos(self.th), math.sin(self.th)
        k = self.slip * self.dt
        self.x += (c * self.vx - s * self.vy) * k
        self.y += (s * self.vx + c * self.vy) * k
        self.th += self.wz * k
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_link'
        o.pose.pose.position.x = self.x
        o.pose.pose.position.y = self.y
        o.pose.pose.orientation.z = math.sin(self.th / 2)
        o.pose.pose.orientation.w = math.cos(self.th / 2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = self.vx, self.vy, self.wz
        self.pub.publish(o)


def main():
    rclpy.init()
    n = FakeBase()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
