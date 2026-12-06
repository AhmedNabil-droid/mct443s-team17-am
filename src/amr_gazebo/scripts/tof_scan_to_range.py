#!/usr/bin/env python3
"""
tof_scan_to_range (simulation only)

Gazebo has no native single-point ToF sensor, so the VL53L1X is simulated as a
narrow cone of rays (gpu_lidar -> /tof/scan). This node converts that cone into
one distance value, exactly like the real VL53L1X reports, and publishes it as
sensor_msgs/Range on /tof/range.

On the real robot, the ESP32 publishes /tof/range directly, so the rest of the
system (perception / control) never knows whether it is simulation or reality.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class TofScanToRange(Node):

    def __init__(self):
        super().__init__('tof_scan_to_range')
        # VL53L1X full field of view = 27 deg
        self.declare_parameter('field_of_view', math.radians(27.0))
        self.declare_parameter('frame_id', 'tof_link')

        self.fov = self.get_parameter('field_of_view').value
        self.frame_id = self.get_parameter('frame_id').value

        self.pub = self.create_publisher(Range, '/tof/range', 10)
        self.sub = self.create_subscription(
            LaserScan, '/tof/scan', self.scan_callback, qos_profile_sensor_data)

        self.get_logger().info('ToF converter running: /tof/scan -> /tof/range')

    def scan_callback(self, scan: LaserScan):
        valid = [r for r in scan.ranges
                 if math.isfinite(r) and scan.range_min <= r <= scan.range_max]

        msg = Range()
        msg.header.stamp = scan.header.stamp
        msg.header.frame_id = self.frame_id
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = float(self.fov)
        msg.min_range = scan.range_min
        msg.max_range = scan.range_max
        # Closest object inside the cone; +inf = nothing detected (REP-117)
        msg.range = min(valid) if valid else float('inf')
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TofScanToRange()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
