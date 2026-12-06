"""
lane_detector_node (Starter template for Perception team)

Subscribes: /camera/image_raw (sensor_msgs/Image)
Publishes:  /lane/error       (geometry_msgs/Vector3)
            x = cross-track error e_y [m or normalized -1..1]
            y = heading error e_psi [rad]
            z = 1.0 if both/valid lane lines detected, 0.0 otherwise
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Image


class LaneDetectorNode(Node):

    def __init__(self):
        super().__init__('lane_detector_node')
        self.pub = self.create_publisher(Vector3, '/lane/error', 10)
        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_cb, qos_profile_sensor_data)
        self.get_logger().info('lane_detector_node ready (waiting for OpenCV logic)')

    def image_cb(self, msg: Image):
        # TODO (Perception team):
        # 1. Convert ROS Image -> OpenCV frame using cv_bridge
        # 2. Crop ROI (lower half), threshold black lane tape
        # 3. Compute lane center -> cross-track error (e_y) & heading error (e_psi)
        err = Vector3()
        err.x = 0.0   # e_y
        err.y = 0.0   # e_psi
        err.z = 0.0   # 1.0 once implemented and valid
        self.pub.publish(err)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectorNode()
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
