"""
controller_node (Starter template for Control team)

Subscribes:
  /lane/error        (geometry_msgs/Vector3: x=e_y, y=e_psi, z=valid)
  /obstacle/detected (std_msgs/Bool)
  /odometry/filtered (nav_msgs/Odometry from EKF)
  /imu/data          (sensor_msgs/Imu)
Publishes:
  /cmd_vel           (geometry_msgs/Twist)

Safety: enable_motion defaults to False so manual teleop works freely until
        the Control team enables autonomous driving (enable_motion:=true).
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


class ControllerNode(Node):

    def __init__(self):
        super().__init__('controller_node')
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('target_speed', 0.4)
        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.target_speed = float(self.get_parameter('target_speed').value)

        self.state = 'LANE_FOLLOW'  # LANE_FOLLOW | SWITCH_LEFT | SWITCH_RIGHT
        self.lane_error = Vector3()
        self.obstacle_detected = False
        self.odom = None
        self.imu = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Vector3, '/lane/error', self.lane_cb, 10)
        self.create_subscription(Bool, '/obstacle/detected', self.obs_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info(
            f'controller_node ready (enable_motion={self.enable_motion})')

    def lane_cb(self, msg: Vector3):
        self.lane_error = msg

    def obs_cb(self, msg: Bool):
        self.obstacle_detected = msg.data

    def odom_cb(self, msg: Odometry):
        self.odom = msg

    def imu_cb(self, msg: Imu):
        self.imu = msg

    def control_loop(self):
        if not self.enable_motion:
            return

        # TODO (Control team):
        # 1. Implement PID / Stanley lateral controller using self.lane_error (e_y, e_psi)
        # 2. Implement Task 2 State Machine (LANE_FOLLOW -> SWITCH_LEFT -> SWITCH_RIGHT)
        #    triggered by self.obstacle_detected and guided by self.odom + self.imu
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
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
