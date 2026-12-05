#!/usr/bin/env python3
"""map_share.py (owner: A) - send the saved arena map from robot 1 to robot 2 as a ROS topic.

mode:=send     (robot 1) watch `map_path`.yaml/.pgm; whenever the files appear or change, load
               them and publish nav_msgs/OccupancyGrid on /coop/map (transient_local, so a
               receiver that starts later still gets the last map).
mode:=receive  (robot 2) take /coop/map and write it to `map_path`.yaml/.pgm, the same
               files nav2_map_server / localization.launch.py load.

Run both in the shared domain (ROS_DOMAIN_ID=42, SUBNET, ROS_STATIC_PEERS=<other robot>);
fast_explore.launch.py share_to:=<robot2-ip> starts the sender that way, and
map_receive.launch.py peer:=<robot1-ip> the receiver. There is exactly one publisher and no
domain_bridge, so the map cannot loop between the robots.

write_map() is also used by fast_explorer.py to save the map when exploration is done. The
files match nav2's map_saver_cli (trinary, occupied >= 65, free <= 25).
"""
import hashlib
import os

import numpy as np
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid

OCC_THRESH, FREE_THRESH = 0.65, 0.25


def write_map(msg, path):
    """OccupancyGrid -> <path>.pgm + <path>.yaml (nav2 map_saver format). Returns the yaml path."""
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    w, h = msg.info.width, msg.info.height
    d = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
    img = np.full((h, w), 205, dtype=np.uint8)              # unknown
    img[(d >= 0) & (d <= int(FREE_THRESH * 100))] = 254      # free
    img[d >= int(OCC_THRESH * 100)] = 0                      # occupied
    img = img[::-1]                                          # image rows go top-down
    with open(path + '.pgm', 'wb') as f:
        f.write(f'P5\n# CREATOR: coop_mbot map_share.py {msg.info.resolution:.3f} m/pix\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())
    o = msg.info.origin
    yaw = 2.0 * np.arctan2(o.orientation.z, o.orientation.w)
    meta = {'image': os.path.basename(path) + '.pgm', 'mode': 'trinary',
            'resolution': round(float(msg.info.resolution), 6),
            'origin': [float(o.position.x), float(o.position.y), float(yaw)],
            'negate': 0, 'occupied_thresh': OCC_THRESH, 'free_thresh': FREE_THRESH}
    with open(path + '.yaml', 'w') as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
    return path + '.yaml'


def read_pgm(fname):
    with open(fname, 'rb') as f:
        raw = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:                                   # magic, width, height, maxval
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            pos = raw.index(b'\n', pos) + 1
            continue
        end = pos
        while not raw[end:end + 1].isspace():
            end += 1
        tokens.append(raw[pos:end])
        pos = end
    pos += 1
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(raw[pos:pos + w * h], dtype=np.uint8).reshape(h, w)


def read_map(yaml_path):
    """<path>.yaml (+ its image) -> OccupancyGrid in frame 'map'."""
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    raw = read_pgm(os.path.join(os.path.dirname(yaml_path), meta['image']))[::-1]
    img = raw.astype(np.float64)
    p = img / 255.0 if meta.get('negate', 0) else (255.0 - img) / 255.0
    data = np.full(img.shape, -1, dtype=np.int8)
    data[p > meta.get('occupied_thresh', OCC_THRESH)] = 100
    data[p < meta.get('free_thresh', FREE_THRESH)] = 0
    if meta.get('mode', 'trinary') == 'trinary':
        data[raw == 205] = -1      # map_saver's "unknown" grey (p = 0.196 would pass free_thresh 0.25)
    m = OccupancyGrid()
    m.header.frame_id = 'map'
    m.info.resolution = float(meta['resolution'])
    m.info.height, m.info.width = img.shape
    ox, oy, yaw = (list(meta['origin']) + [0.0])[:3]
    m.info.origin.position.x, m.info.origin.position.y = float(ox), float(oy)
    m.info.origin.orientation.z, m.info.origin.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
    m.data = data.ravel().tolist()
    return m


class MapShare(Node):
    def __init__(self):
        super().__init__('map_share')
        self.mode = self.declare_parameter('mode', 'send').value
        self.path = os.path.expanduser(self.declare_parameter('map_path', '~/maps/arena').value)
        self.topic = self.declare_parameter('topic', '/coop/map').value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.last_digest = None
        if self.mode == 'send':
            self.pub = self.create_publisher(OccupancyGrid, self.topic, latched)
            self.create_timer(2.0, self.check_file)
            self.get_logger().info(f'sending {self.path}.yaml on {self.topic} whenever it appears or changes')
            self.check_file()
        elif self.mode == 'receive':
            self.create_subscription(OccupancyGrid, self.topic, self.on_map, latched)
            self.get_logger().info(f'waiting for a map on {self.topic}; will write {self.path}.yaml/.pgm')
        else:
            raise ValueError("mode must be 'send' or 'receive'")

    def digest(self):
        h = hashlib.sha1()
        for ext in ('.yaml', '.pgm'):
            with open(self.path + ext, 'rb') as f:
                h.update(f.read())
        return h.hexdigest()

    def check_file(self):
        if not (os.path.exists(self.path + '.yaml') and os.path.exists(self.path + '.pgm')):
            return
        try:
            dg = self.digest()
            if dg == self.last_digest:
                return
            m = read_map(self.path + '.yaml')
        except (OSError, ValueError, KeyError, yaml.YAMLError) as e:   # file being written: retry
            self.get_logger().warn(f'could not read the map yet ({e}); retrying')
            return
        m.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(m)
        self.last_digest = dg
        self.get_logger().info(f'published {m.info.width}x{m.info.height} map '
                               f'({m.info.width * m.info.resolution:.2f} x {m.info.height * m.info.resolution:.2f} m)')

    def on_map(self, m):
        out = write_map(m, self.path)
        self.get_logger().info(f'received {m.info.width}x{m.info.height} map -> {out}')


def main():
    rclpy.init()
    node = MapShare()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
