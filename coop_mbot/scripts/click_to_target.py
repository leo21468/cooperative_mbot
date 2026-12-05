#!/usr/bin/env python3
"""click_to_target.py (owner: A) - add auction targets by clicking on the map.

Subscribes  /clicked_point  geometry_msgs/PointStamped  (RViz "Publish Point", Foxglove point tool)
            /goal_pose      geometry_msgs/PoseStamped   (RViz "2D Goal Pose", Foxglove pose tool)
Calls       /coop/add_target  coop_interfaces/AddTarget (the auctioneer)

Optional operator convenience; the command-line `ros2 service call /coop/add_target ...`
keeps working. Run it on the machine that runs the auctioneer (robot1).

Clicks must be in the shared map frame (parameter `frame`, default "map"); clicks in any
other frame are ignored instead of being sent as wrong coordinates. Clicks closer together
than `min_interval` seconds are dropped, so a double click does not create two targets.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from coop_interfaces.srv import AddTarget


class ClickToTarget(Node):
    def __init__(self):
        super().__init__('click_to_target')
        self.frame = self.declare_parameter('frame', 'map').value
        self.min_interval = self.declare_parameter('min_interval', 0.5).value
        self.last_click = None

        self.client = self.create_client(AddTarget, '/coop/add_target')
        self.create_subscription(PointStamped, '/clicked_point',
                                 lambda m: self.on_click(m.header.frame_id, m.point.x, m.point.y), 10)
        self.create_subscription(PoseStamped, '/goal_pose',
                                 lambda m: self.on_click(m.header.frame_id, m.pose.position.x,
                                                         m.pose.position.y), 10)
        self.get_logger().info(
            f'click_to_target ready: click in frame "{self.frame}" to add a target')

    def on_click(self, frame_id, x, y):
        # Empty frame_id is treated as the expected frame (hand-published test messages).
        if frame_id and frame_id.lstrip('/') != self.frame:
            self.get_logger().warn(
                f'ignored click in frame "{frame_id}"; set the display frame to "{self.frame}"')
            return

        now = self.get_clock().now()
        if self.last_click is not None and \
                (now - self.last_click).nanoseconds * 1e-9 < self.min_interval:
            self.get_logger().info('ignored repeated click')
            return
        self.last_click = now

        if not self.client.service_is_ready():
            self.get_logger().error(
                '/coop/add_target not available: is coordinator.launch.py running '
                '(and with the same ROS_DOMAIN_ID / discovery range)?')
            return

        req = AddTarget.Request()
        req.x, req.y = float(x), float(y)
        self.get_logger().info(f'adding target at ({req.x:.2f}, {req.y:.2f})')
        self.client.call_async(req).add_done_callback(
            lambda fut: self.on_response(fut, req.x, req.y))

    def on_response(self, fut, x, y):
        try:
            res = fut.result()
        except Exception as e:  # noqa: BLE001 - report any service failure
            self.get_logger().error(f'add_target ({x:.2f}, {y:.2f}) failed: {e}')
            return
        self.get_logger().info(f'target {res.target_id} added at ({x:.2f}, {y:.2f})')


def main():
    rclpy.init()
    node = ClickToTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
