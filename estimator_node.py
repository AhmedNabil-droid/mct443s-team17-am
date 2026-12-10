import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32
from geometry_msgs.msg import Twist
import math

class StateEstimatorNode(Node):
    def __init__(self):
        super().__init__('state_estimator_node')
        
        self.wheel_radius = 0.043
        self.ppr = 374
        self.last_ticks = None
        self.last_time = self.get_clock().now()
        
        self.current_speed = 0.0
        self.current_heading = 0.0

        self.create_subscription(Int32, '/wheel_ticks', self.encoder_callback, 10)
        self.create_subscription(Float32, '/imu_yaw', self.imu_callback, 10)

        self.state_pub = self.create_publisher(Twist, '/estimated_state', 10)
        self.timer = self.create_timer(0.05, self.publish_state)
        self.get_logger().info('State Estimator Node Started Successfully!')

    def encoder_callback(self, msg):
        now = self.get_clock().now()
        if self.last_ticks is None:
            self.last_ticks = msg.data
            self.last_time = now
            return

        dt = (now - self.last_time).nanoseconds / 1e9
        if dt > 0:
            delta_ticks = msg.data - self.last_ticks
            distance = (delta_ticks / self.ppr) * (2 * math.pi * self.wheel_radius)
            self.current_speed = distance / dt
            self.last_ticks = msg.data
            self.last_time = now

    def imu_callback(self, msg):
        self.current_heading = msg.data

    def publish_state(self):
        out = Twist()
        out.linear.x = float(self.current_speed)
        out.angular.z = float(self.current_heading)
        self.state_pub.publish(out)

def main(args=None):
    rclpy.init(args=args)
    node = StateEstimatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
