#!/usr/bin/env python3
"""pose_sample.py (owner: B) - average this robot's map->base_link pose over a few seconds.

  ros2 run coop_control pose_sample.py        # 5 s
  ros2 run coop_control pose_sample.py 10

Prints x, y (m) and yaw (deg, CCW from +x) plus their spread while the robot stands still.
Reads TF rather than /amcl_pose, which AMCL only publishes after the robot moves.
Used to check localization against tape-measured points (docs/ROBOT_RUNBOOK.md).
"""
import math
import statistics as st
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else 5.0
    rclpy.init()
    node = Node('pose_sample')
    buf = Buffer()
    TransformListener(buf, node)
    xs, ys, yaws = [], [], []
    end = time.time() + dur + 1.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = buf.lookup_transform('map', 'base_link', Time())
        except Exception:
            continue
        q = t.transform.rotation
        xs.append(t.transform.translation.x)
        ys.append(t.transform.translation.y)
        yaws.append(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
    node.destroy_node()
    rclpy.try_shutdown()
    if len(xs) < 2:
        sys.exit('no map->base_link TF: is localization running?')
    yaw = math.degrees(math.atan2(sum(map(math.sin, yaws)), sum(map(math.cos, yaws))))
    print(f'x={st.mean(xs):.3f} y={st.mean(ys):.3f} yaw={yaw:.1f}deg  '
          f'(std x={st.stdev(xs) * 100:.1f}cm y={st.stdev(ys) * 100:.1f}cm, {len(xs)} samples)')


if __name__ == '__main__':
    main()
