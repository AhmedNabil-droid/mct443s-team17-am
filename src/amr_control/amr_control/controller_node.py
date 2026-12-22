"""
controller_node (Stanley + IMU Heading Stabilization + Task 2 Lane-Switching State Machine)

Subscribes:
  /lane/error        (geometry_msgs/Vector3: x=e_y [m], y=e_psi [rad], z=valid [0/1])
  /obstacle/detected (std_msgs/Bool)
  /tof/range         (sensor_msgs/Range)
  /odometry/filtered (nav_msgs/Odometry from EKF)
  /imu/data          (sensor_msgs/Imu)

Publishes:
  /cmd_vel           (geometry_msgs/Twist)
"""
import math

import rclpy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, String


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


class ControllerNode(Node):

    def __init__(self):
        super().__init__('controller_node')

        self.declare_parameter('enable_motion', False)
        self.declare_parameter('task', 2)  # 1 = Lane Following, 2 = Obstacle Avoidance
        self.declare_parameter('target_speed', 0.65)
        self.declare_parameter('switch_speed', 0.45)
        self.declare_parameter('ramp_time_sec', 0.8)
        self.declare_parameter('track_length', 10.20)
        self.declare_parameter('lane_width', 0.40)

        # Lateral / Stanley + IMU gains
        self.declare_parameter('k_stanley', 1.6)
        self.declare_parameter('k_heading', 1.4)
        self.declare_parameter('k_yaw_rate', 0.12)
        self.declare_parameter('max_angular', 1.8)

        # Lane-switch trajectory gains (critically damped S-curve)
        self.declare_parameter('k_lat_switch', 1.6)
        self.declare_parameter('k_yaw_switch', 2.2)
        self.declare_parameter('max_switch_yaw', 0.45)
        self.declare_parameter('switch_cooldown_sec', 1.5)

        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.task = int(self.get_parameter('task').value)
        self.target_speed = float(self.get_parameter('target_speed').value)
        self.switch_speed = float(self.get_parameter('switch_speed').value)
        self.ramp_time_sec = max(0.0, float(self.get_parameter('ramp_time_sec').value))
        self.track_length = float(self.get_parameter('track_length').value)
        self.lane_width = float(self.get_parameter('lane_width').value)

        self.k_stanley = float(self.get_parameter('k_stanley').value)
        self.k_heading = float(self.get_parameter('k_heading').value)
        self.k_yaw_rate = float(self.get_parameter('k_yaw_rate').value)
        self.max_angular = float(self.get_parameter('max_angular').value)

        self.k_lat_switch = float(self.get_parameter('k_lat_switch').value)
        self.k_yaw_switch = float(self.get_parameter('k_yaw_switch').value)
        self.max_switch_yaw = float(self.get_parameter('max_switch_yaw').value)
        self.switch_cooldown_sec = float(self.get_parameter('switch_cooldown_sec').value)

        # State machine:
        #   LANE_FOLLOW_RIGHT -> SWITCH_TO_LEFT -> LANE_FOLLOW_LEFT -> SWITCH_TO_RIGHT
        #   -> LANE_FOLLOW_FINAL -> FINISHED
        self.state = 'LANE_FOLLOW_RIGHT'
        self.lane_error = Vector3()
        self.obstacle_detected = False
        self.tof_range = float('inf')

        self.has_odom = False
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.current_speed = 0.0
        self.imu_wz = 0.0

        self.y_target = 0.0
        self.start_time_ns = None
        self.last_switch_done_ns = -10**12

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lane_hint_pub = self.create_publisher(String, '/control/target_lane', 10)
        self.create_subscription(Vector3, '/lane/error', self.lane_cb, 10)
        self.create_subscription(Bool, '/obstacle/detected', self.obs_cb, 10)
        self.create_subscription(Range, '/tof/range', self.tof_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info(
            f'controller_node ready (task={self.task}, enable_motion={self.enable_motion}, '
            f'target_speed={self.target_speed:.2f} m/s)'
        )

    def lane_cb(self, msg: Vector3):
        self.lane_error = msg

    def obs_cb(self, msg: Bool):
        self.obstacle_detected = msg.data

    def tof_cb(self, msg: Range):
        self.tof_range = msg.range

    def odom_cb(self, msg: Odometry):
        self.has_odom = True
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.current_speed = msg.twist.twist.linear.x

    def imu_cb(self, msg: Imu):
        self.imu_wz = msg.angular_velocity.z

    def _lane_follow_cmd(self, target_v: float):
        """Compute Stanley + IMU-damped lane centering command."""
        if self.lane_error.z > 0.5:
            e_y = self.lane_error.x
            e_psi = self.lane_error.y
            v_eff = max(abs(self.current_speed), 0.20)
            omega = (
                self.k_heading * e_psi
                + math.atan2(self.k_stanley * e_y, v_eff)
                - self.k_yaw_rate * self.imu_wz
            )
            # Slow down slightly when correcting a larger lateral/heading offset
            if abs(e_y) > 0.06 or abs(e_psi) > 0.15:
                v_cmd = min(target_v, self.switch_speed)
            else:
                v_cmd = target_v
        else:
            # Fallback heading hold using EKF + IMU (keep speed near finish line if aligned)
            omega = (
                self.k_heading * normalize_angle(0.0 - self.current_yaw)
                - self.k_yaw_rate * self.imu_wz
            )
            if self.current_x >= 9.5 and abs(self.current_yaw) < 0.08:
                v_cmd = target_v
            else:
                v_cmd = min(target_v, 0.25)

        return v_cmd, clamp(omega, -self.max_angular, self.max_angular)

    def _lane_switch_cmd(self, y_target: float):
        """Smooth S-curve lane-change controller using EKF y and yaw + IMU damping."""
        dy = y_target - self.current_y
        yaw_des = clamp(self.k_lat_switch * dy, -self.max_switch_yaw, self.max_switch_yaw)
        yaw_err = normalize_angle(yaw_des - self.current_yaw)
        omega = self.k_yaw_switch * yaw_err - self.k_yaw_rate * self.imu_wz
        return self.switch_speed, clamp(omega, -self.max_angular, self.max_angular)

    def _publish_cmd(self, v: float, omega: float):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(omega)
        self.cmd_pub.publish(cmd)

        hint = String()
        if self.task == 1:
            hint.data = 'AUTO'
        elif self.state in ('SWITCH_TO_LEFT', 'LANE_FOLLOW_LEFT'):
            hint.data = 'LEFT'
        else:
            hint.data = 'RIGHT'
        self.lane_hint_pub.publish(hint)

    def control_loop(self):
        if not self.enable_motion:
            return

        if not self.has_odom:
            self._publish_cmd(0.0, 0.0)
            return

        now_ns = self.get_clock().now().nanoseconds
        if self.start_time_ns is None:
            self.start_time_ns = now_ns
            self.get_logger().info(f'Started Task {self.task} run!')

        if self.state == 'FINISHED':
            self._publish_cmd(0.0, 0.0)
            return

        # Finish line check (both Task 1 and Task 2)
        if self.current_x >= self.track_length:
            elapsed = (now_ns - self.start_time_ns) / 1e9
            self.state = 'FINISHED'
            self._publish_cmd(0.0, 0.0)
            self.get_logger().info(
                f'TASK {self.task} FINISHED at x={self.current_x:.2f} m in {elapsed:.2f} s!'
            )
            return

        # Smooth takeoff speed ramp (prevents rear-wheel slip on start for both Task 1 & Task 2)
        elapsed_run = (now_ns - self.start_time_ns) / 1e9
        ramp = min(1.0, elapsed_run / self.ramp_time_sec) if self.ramp_time_sec > 0.0 else 1.0
        v_cruise = max(0.20, self.target_speed * ramp) if ramp < 1.0 else self.target_speed

        # ---------------- Task 1: Single-Lane Following ----------------
        if self.task == 1:
            v_cmd, omega_cmd = self._lane_follow_cmd(v_cruise)
            self._publish_cmd(v_cmd, omega_cmd)
            return

        # ---------------- Task 2: Two-Lane Obstacle Avoidance ----------
        cooldown_ok = (now_ns - self.last_switch_done_ns) >= int(self.switch_cooldown_sec * 1e9)

        if self.state == 'LANE_FOLLOW_RIGHT':
            if self.obstacle_detected and cooldown_ok:
                self.y_target = self.current_y + self.lane_width
                self.state = 'SWITCH_TO_LEFT'
                self.get_logger().warning(
                    f'Obstacle 1 detected (tof={self.tof_range:.2f} m, x={self.current_x:.2f} m) '
                    f'-> SWITCH_TO_LEFT (y_target={self.y_target:+.2f} m)'
                )
                v_cmd, omega_cmd = self._lane_switch_cmd(self.y_target)
            else:
                v_cmd, omega_cmd = self._lane_follow_cmd(v_cruise)

        elif self.state == 'SWITCH_TO_LEFT':
            dy = abs(self.y_target - self.current_y)
            cam_centered = (self.lane_error.z > 0.5 and abs(self.lane_error.x) < 0.10)
            if (dy < 0.05 and abs(self.current_yaw) < 0.08 and cam_centered) or (
                dy < 0.03 and abs(self.current_yaw) < 0.06
            ):
                self.state = 'LANE_FOLLOW_LEFT'
                self.last_switch_done_ns = now_ns
                self.get_logger().info(
                    f'Entered LEFT lane at x={self.current_x:.2f} m, y={self.current_y:+.2f} m'
                )
                v_cmd, omega_cmd = self._lane_follow_cmd(v_cruise)
            else:
                v_cmd, omega_cmd = self._lane_switch_cmd(self.y_target)

        elif self.state == 'LANE_FOLLOW_LEFT':
            if self.obstacle_detected and cooldown_ok:
                self.y_target = self.current_y - self.lane_width
                self.state = 'SWITCH_TO_RIGHT'
                self.get_logger().warning(
                    f'Obstacle 2 detected (tof={self.tof_range:.2f} m, x={self.current_x:.2f} m) '
                    f'-> SWITCH_TO_RIGHT (y_target={self.y_target:+.2f} m)'
                )
                v_cmd, omega_cmd = self._lane_switch_cmd(self.y_target)
            else:
                v_cmd, omega_cmd = self._lane_follow_cmd(v_cruise)

        elif self.state == 'SWITCH_TO_RIGHT':
            dy = abs(self.y_target - self.current_y)
            cam_centered = (self.lane_error.z > 0.5 and abs(self.lane_error.x) < 0.10)
            if (dy < 0.05 and abs(self.current_yaw) < 0.08 and cam_centered) or (
                dy < 0.03 and abs(self.current_yaw) < 0.06
            ):
                self.state = 'LANE_FOLLOW_FINAL'
                self.last_switch_done_ns = now_ns
                self.get_logger().info(
                    f'Returned to RIGHT lane at x={self.current_x:.2f} m, y={self.current_y:+.2f} m'
                )
                v_cmd, omega_cmd = self._lane_follow_cmd(v_cruise)
            else:
                v_cmd, omega_cmd = self._lane_switch_cmd(self.y_target)

        else:  # LANE_FOLLOW_FINAL
            v_cmd, omega_cmd = self._lane_follow_cmd(v_cruise)

        self._publish_cmd(v_cmd, omega_cmd)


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
