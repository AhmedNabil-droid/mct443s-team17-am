import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math

class StateEstimatorSimNode(Node):
    def __init__(self):
        super().__init__('state_estimator_sim_node')

        self.current_speed = 0.0
        self.current_heading = 0.0

        self.state_pub = self.create_publisher(Twist, '/estimated_state', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.get_logger().info('State Estimator (SIMULATION /odom) Started!')

    def odom_callback(self, msg):
        self.current_speed = msg.twist.twist.linear.x

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_heading = math.atan2(siny_cosp, cosy_cosp)

        state = Twist()
        state.linear.x = float(self.current_speed)
        state.angular.z = float(self.current_heading)
        self.state_pub.publish(state)

def main(args=None):
    rclpy.init(args=args)
    node = StateEstimatorSimNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
