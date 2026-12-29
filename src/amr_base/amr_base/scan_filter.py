#!/usr/bin/env python3
"""
LaserScan self-occlusion filter for the AMR's 4 vertical chassis pillars.

How it works:
  1. Subscribes to raw LiDAR scans on /scan_raw (from sllidar_node).
  2. For each laser beam i, computes its angle in degrees:
         angle_deg = degrees(angle_min + i * angle_increment)
  3. If the beam falls inside one of the 4 pillar wedges (min_deg..max_deg)
     AND its measured range is closer than max_range_m (the pillar itself,
     NOT a wall behind it), sets that beam to NaN.
  4. Publishes the cleaned scan on /scan.

Why NaN instead of 0.0 or inf?
  - 0.0  : can be treated as a hit right at the LiDAR or an error.
  - inf  : tells costmap_2d / slam_toolbox that the ray was CLEAR all the way
           to max range, which would erase real walls behind the pillar.
  - NaN  : standard ROS meaning for "invalid/occluded beam — ignore it"
           (neither marks an obstacle nor clears free space).
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# Measured from live /scan_raw on this AMR across two runs (Dec 23 20:45 and 20:53,
# where the LiDAR angle shifted +15 deg rigidly between restarts).
# Wide enough to catch the 4 diagonal corner pillars even with +/-15 deg drift,
# while leaving the entire front cone (-36..+46 deg) clear down to min_range (0.15 m)
# and keeping walls behind the pillars (> 0.36 m) completely intact.
# Flat list of triplets: [min_deg, max_deg, max_range_m, ...]
DEFAULT_PILLAR_MASKS_DEG = [
    -142.0, -104.0, 0.36,  # Rear-Right pillar  (-132..-123 deg / shifted -112 deg, r~0.29..0.31 m)
    -70.0,  -36.0,  0.34,  # Front-Right pillar (-62..-52 deg   / shifted -44 deg,  r~0.25..0.27 m)
    46.0,    82.0,  0.34,  # Front-Left pillar  (+55..+65 deg   / shifted +73 deg,  r~0.23..0.24 m)
    124.0,  164.0,  0.36,  # Rear-Left pillar   (+134..+144 deg / shifted +155 deg, r~0.27..0.29 m)
]


def _wrap_deg(angle_deg: float) -> float:
    return ((angle_deg + 180.0) % 360.0) - 180.0


class ScanFilterNode(Node):
    def __init__(self):
        super().__init__('scan_filter')

        self.input_topic = self.declare_parameter('input_topic', 'scan_raw').value
        self.output_topic = self.declare_parameter('output_topic', 'scan').value
        # Only drop RPLiDAR A1 near-field noise (< 0.15 m), NOT 0.35 m!
        # A 360-deg min_range=0.35 m erased people standing right in front of the robot.
        # The 4 diagonal pillars are masked selectively via pillar_masks_deg instead.
        self.min_range = float(self.declare_parameter('min_range', 0.15).value)
        flat_masks = self.declare_parameter('pillar_masks_deg', DEFAULT_PILLAR_MASKS_DEG).value
        mask_mode = self.declare_parameter('mask_value', 'nan').value
        self.mask_val = float('inf') if mask_mode == 'inf' else float('nan')

        if len(flat_masks) % 3 != 0:
            raise ValueError(
                'pillar_masks_deg must contain triplets: [min_deg, max_deg, max_range_m, ...]'
            )
        self.masks = [
            (float(flat_masks[i]), float(flat_masks[i + 1]), float(flat_masks[i + 2]))
            for i in range(0, len(flat_masks), 3)
        ]

        # Subscribe with BEST_EFFORT so it works with any sensor publisher QoS.
        self.create_subscription(
            LaserScan, self.input_topic, self.on_scan, qos_profile_sensor_data
        )
        # Publish RELIABLE (matching sllidar_node) so both RELIABLE and BEST_EFFORT
        # subscribers (slam_toolbox, amcl, costmaps, rviz2) can connect.
        pub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(LaserScan, self.output_topic, pub_qos)

        self.get_logger().info(
            f'scan_filter: {self.input_topic} -> {self.output_topic} | '
            f'min_range={self.min_range:.2f}m | '
            f'{len(self.masks)} angle masks (mask_value={mask_mode})'
        )

    def _is_pillar(self, angle_deg: float, rng: float) -> bool:
        if not math.isfinite(rng):
            return False
        if self.min_range > 0.0 and rng < self.min_range:
            return True
        ang = _wrap_deg(angle_deg)
        for min_deg, max_deg, max_r in self.masks:
            if min_deg <= ang <= max_deg and rng <= max_r:
                return True
        return False

    def on_scan(self, msg: LaserScan):
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.intensities = msg.intensities

        ranges = list(msg.ranges)
        ang = msg.angle_min
        inc = msg.angle_increment
        rad_to_deg = 180.0 / math.pi
        mask_val = self.mask_val

        for i, r in enumerate(ranges):
            if self._is_pillar(ang * rad_to_deg, r):
                ranges[i] = mask_val
            ang += inc

        out.ranges = ranges
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
