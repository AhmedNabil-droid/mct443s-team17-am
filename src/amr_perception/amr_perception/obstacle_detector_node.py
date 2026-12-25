"""
obstacle_detector_node (VL53L1X ToF obstacle detection with debounce)

Subscribes: /tof/range         (sensor_msgs/Range)
Publishes:  /obstacle/detected (std_msgs/Bool)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool


class ObstacleDetectorNode(Node):

    def __init__(self):
        super().__init__('obstacle_detector_node')
        # 1.00 m threshold keeps the 27 deg ToF cone inside the 40 cm lane
        # (half-width 0.24 m < 0.275 m gap to adjacent-lane obstacle) while
        # giving ~1.0 m ahead of the nose to execute a smooth lane switch.
        self.declare_parameter('obstacle_threshold', 1.00)
        self.declare_parameter('debounce_count', 2)
        self.threshold = float(self.get_parameter('obstacle_threshold').value)
        self.debounce_count = max(1, int(self.get_parameter('debounce_count').value))

        self._hit_streak = 0
        self._detected = False

        self.pub = self.create_publisher(Bool, '/obstacle/detected', 10)
        self.sub = self.create_subscription(Range, '/tof/range', self.range_cb, qos_profile_sensor_data)
        self.get_logger().info(
            f'obstacle_detector_node ready (threshold={self.threshold:.2f} m, '
            f'debounce={self.debounce_count})'
        )

    def range_cb(self, msg: Range):
        hit = (
            math.isfinite(msg.range)
            and msg.min_range <= msg.range <= self.threshold
        )
        if hit:
            self._hit_streak += 1
            if self._hit_streak >= self.debounce_count:
                self._detected = True
        else:
            self._hit_streak = 0
            self._detected = False

        out = Bool()
        out.data = self._detected
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectorNode()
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
