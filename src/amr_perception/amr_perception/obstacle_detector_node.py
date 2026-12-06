"""
obstacle_detector_node (Working node for VL53L1X ToF obstacle detection)

Subscribes: /tof/range         (sensor_msgs/Range)
Publishes:  /obstacle/detected (std_msgs/Bool)
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Bool


class ObstacleDetectorNode(Node):

    def __init__(self):
        super().__init__('obstacle_detector_node')
        self.declare_parameter('obstacle_threshold', 1.2)  # meters
        self.threshold = float(self.get_parameter('obstacle_threshold').value)

        self.pub = self.create_publisher(Bool, '/obstacle/detected', 10)
        self.sub = self.create_subscription(Range, '/tof/range', self.range_cb, 10)
        self.get_logger().info(
            f'obstacle_detector_node ready (threshold = {self.threshold:.2f} m)')

    def range_cb(self, msg: Range):
        detected = (
            math.isfinite(msg.range)
            and msg.min_range <= msg.range <= self.threshold
        )
        out = Bool()
        out.data = detected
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
