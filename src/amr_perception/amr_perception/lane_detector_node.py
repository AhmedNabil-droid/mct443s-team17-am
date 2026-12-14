"""
lane_detector_node (Starter template for Perception / Camera team)

Subscribes:
  /camera/image_raw  (sensor_msgs/Image)

Publishes:
  /lane_offset       (std_msgs/Float32)   -> lateral error [m] for estimation_control/controller_node
  /lane/error        (geometry_msgs/Vector3) -> x=e_y [m], y=e_psi [rad], z=valid (1.0/0.0)
  /camera/lane_debug (sensor_msgs/Image)  -> annotated OpenCV image showing detected lane lines
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Image
from std_msgs.msg import Float32


class LaneDetectorNode(Node):

    def __init__(self):
        super().__init__('lane_detector_node')
        self.offset_pub = self.create_publisher(Float32, '/lane_offset', 10)
        self.error_pub = self.create_publisher(Vector3, '/lane/error', 10)
        self.debug_pub = self.create_publisher(Image, '/camera/lane_debug', 10)
        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_cb, qos_profile_sensor_data)
        self.get_logger().info('lane_detector_node ready (waiting for Perception OpenCV code)')

    def image_cb(self, msg: Image):
        # TODO (Perception team):
        # 1. Convert ROS Image -> OpenCV BGR frame using cv_bridge
        # 2. Crop lower ROI, detect left & right black lane tape borders
        # 3. Compute lateral offset e_y [m] and heading error e_psi [rad]
        # 4. Draw detected lane lines + center on frame and publish to /camera/lane_debug
        offset = Float32()
        offset.data = 0.0
        self.offset_pub.publish(offset)

        err = Vector3()
        err.x = 0.0   # e_y [m]
        err.y = 0.0   # e_psi [rad]
        err.z = 0.0   # 1.0 once valid lane is detected
        self.error_pub.publish(err)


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
