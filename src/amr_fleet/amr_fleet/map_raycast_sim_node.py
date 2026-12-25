#!/usr/bin/env python3
"""
OccupancyGrid Raycasting LiDAR Simulator for ADAM Service Robot.

Reads the live /map (nav_msgs/OccupancyGrid) from Nav2 map_server and
raycasts 360 laser beams from the robot's simulated TF pose so AMCL, local
costmap, and the web dashboard work realistically on any saved map (cabin1,
roomtest, etc.) without physical hardware plugged in.
"""

import math
from typing import Optional

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class MapRaycastSimNode(Node):
    def __init__(self):
        super().__init__('map_raycast_sim')
        self.num_beams = int(self.declare_parameter('num_beams', 360).value)
        self.range_max = float(self.declare_parameter('range_max', 12.0).value)
        self.range_min = float(self.declare_parameter('range_min', 0.15).value)
        self.scan_hz = float(self.declare_parameter('scan_hz', 10.0).value)

        self.map_grid: Optional[np.ndarray] = None
        self.map_res = 0.05
        self.map_ox = 0.0
        self.map_oy = 0.0
        self.map_w = 0
        self.map_h = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_timer(1.0 / max(1.0, self.scan_hz), self._tick)
        self.get_logger().info('map_raycast_sim active: waiting for /map...')

    def _on_map(self, msg: OccupancyGrid):
        w = msg.info.width
        h = msg.info.height
        arr = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        self.map_grid = arr
        self.map_res = float(msg.info.resolution)
        self.map_ox = float(msg.info.origin.position.x)
        self.map_oy = float(msg.info.origin.position.y)
        self.map_w = w
        self.map_h = h
        self.get_logger().info(f'Loaded /map {w}x{h} @ {self.map_res} m/px for raycast sim')

    def _tick(self):
        if self.map_grid is None:
            return

        rx, ry, ryaw = 0.0, 0.0, 0.0
        for parent in ('map', 'odom'):
            try:
                t = self.tf_buffer.lookup_transform(parent, 'laser_frame', rclpy.time.Time())
                rx = float(t.transform.translation.x)
                ry = float(t.transform.translation.y)
                ryaw = 2.0 * math.atan2(t.transform.rotation.z, t.transform.rotation.w)
                break
            except Exception:
                continue

        # Vectorized raycast against OccupancyGrid for low CPU
        angles = np.linspace(-math.pi, math.pi, self.num_beams, endpoint=False)
        global_angles = angles + ryaw
        step = self.map_res * 0.85
        steps = np.arange(self.range_min, self.range_max, step, dtype=np.float32)

        # Shape: (num_beams, num_steps)
        xs = rx + np.cos(global_angles)[:, None] * steps[None, :]
        ys = ry + np.sin(global_angles)[:, None] * steps[None, :]

        gx = np.floor((xs - self.map_ox) / self.map_res).astype(np.int32)
        gy = np.floor((ys - self.map_oy) / self.map_res).astype(np.int32)

        in_bounds = (gx >= 0) & (gx < self.map_w) & (gy >= 0) & (gy < self.map_h)
        gx_c = np.clip(gx, 0, self.map_w - 1)
        gy_c = np.clip(gy, 0, self.map_h - 1)

        occ = self.map_grid[gy_c, gx_c] >= 65
        hits = in_bounds & occ

        has_hit = hits.any(axis=1)
        first_idx = np.argmax(hits, axis=1)
        ranges = np.where(has_hit, steps[first_idx], self.range_max).astype(np.float32)

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_frame'
        msg.angle_min = float(angles[0])
        msg.angle_max = float(angles[-1])
        msg.angle_increment = float(2.0 * math.pi / self.num_beams)
        msg.time_increment = 0.0
        msg.scan_time = float(1.0 / self.scan_hz)
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = ranges.tolist()
        self.scan_pub.publish(msg)


def main():
    rclpy.init()
    node = MapRaycastSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
