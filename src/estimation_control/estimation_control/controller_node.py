import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist
import math

class MotionControllerNode(Node):
    def __init__(self):
        super().__init__('motion_controller_node')

        self.declare_parameter('enable_lane_switch', True)
        self.enable_lane_switch = self.get_parameter('enable_lane_switch').value
        self.declare_parameter('enable_motion', True)
        self.enable_motion = self.get_parameter('enable_motion').value

        self.current_speed = 0.0
        self.current_heading = 0.0
        self.lane_offset = 0.0

        self.current_lane = 'RIGHT'
        self.lane_width = 0.40
        self.target_offset = 0.0
        self.last_obstacle_state = False

        self.k_stanley = 1.5
        self.k_heading = 1.0
        self.cruise_speed = 0.5
        self.switch_speed = 0.3

        self.create_subscription(Twist, '/estimated_state', self.state_callback, 10)
        self.create_subscription(Float32, '/lane_offset', self.lane_callback, 10)
        self.create_subscription(Bool, '/obstacle_detected', self.obstacle_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.control_loop)

        mode_str = 'TASK 2 (Obstacle Avoidance)' if self.enable_lane_switch else 'TASK 1 (Lane Keeping Only)'
        self.get_logger().info(f'Motion Controller Started in {mode_str}!')

    def state_callback(self, msg):
        self.current_speed = msg.linear.x
        self.current_heading = msg.angular.z

    def lane_callback(self, msg):
        self.lane_offset = msg.data

    def obstacle_callback(self, msg):
        if not self.enable_lane_switch:
            return
        if msg.data and not self.last_obstacle_state:
            if self.current_lane == 'RIGHT':
                self.current_lane = 'LEFT'
                self.target_offset = self.lane_width
                self.get_logger().warn('Obstacle 1 Detected! Switching to LEFT lane.')
            elif self.current_lane == 'LEFT':
                self.current_lane = 'RIGHT'
                self.target_offset = 0.0
                self.get_logger().warn('Obstacle 2 Detected! Switching back to RIGHT lane.')
        self.last_obstacle_state = msg.data

    def control_loop(self):
        if not self.enable_motion:
            return
        lateral_error = self.target_offset - self.lane_offset
        v_safe = max(self.current_speed, 0.1)
        stanley_term = math.atan2(self.k_stanley * lateral_error, v_safe)
        angular_cmd = (self.k_heading * (-self.current_heading)) + stanley_term

        linear_cmd = self.switch_speed if abs(lateral_error) > 0.10 else self.cruise_speed

        cmd = Twist()
        cmd.linear.x = float(linear_cmd)
        cmd.angular.z = float(max(min(angular_cmd, 1.5), -1.5))
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = MotionControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
