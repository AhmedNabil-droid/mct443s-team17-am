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
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, Float32, String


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
        self.declare_parameter('target_speed', 0.55)
        self.declare_parameter('switch_speed', 0.38)
        self.declare_parameter('track_length', 10.00)  # <= 0.0 means unlimited (stop when lane ends)
        self.declare_parameter('lane_width', 0.40)
        self.declare_parameter('stop_on_lane_lost', False)
        self.declare_parameter('lane_lost_timeout_sec', 2.50)

        # Lateral / Stanley + IMU gains
        self.declare_parameter('k_stanley', 1.6)
        self.declare_parameter('k_heading', 1.4)
        self.declare_parameter('k_yaw_rate', 0.12)
        self.declare_parameter('k_d_lat', 0.0)        # Lateral error derivative damping (real car)
        self.declare_parameter('ey_deadband', 0.0)    # Center deadband [m] (e.g. 0.012 on real car)
        self.declare_parameter('max_angular', 1.8)
        self.declare_parameter('max_omega_step', 0.0) # Slew limit per step [rad/s] (0 = disabled)

        # Lane-switch trajectory gains (critically damped S-curve)
        self.declare_parameter('k_lat_switch', 1.4)
        self.declare_parameter('k_yaw_switch', 1.8)
        self.declare_parameter('max_switch_yaw', 0.38)
        self.declare_parameter('max_angular_switch', 0.75)
        self.declare_parameter('switch_timeout_sec', 4.0)
        self.declare_parameter('switch_cooldown_sec', 0.5)

        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.task = int(self.get_parameter('task').value)
        self.target_speed = float(self.get_parameter('target_speed').value)
        self.switch_speed = float(self.get_parameter('switch_speed').value)
        self.track_length = float(self.get_parameter('track_length').value)
        self.lane_width = float(self.get_parameter('lane_width').value)
        self.stop_on_lane_lost = bool(self.get_parameter('stop_on_lane_lost').value)
        self.lane_lost_timeout_sec = float(self.get_parameter('lane_lost_timeout_sec').value)

        self.k_stanley = float(self.get_parameter('k_stanley').value)
        self.k_heading = float(self.get_parameter('k_heading').value)
        self.k_yaw_rate = float(self.get_parameter('k_yaw_rate').value)
        self.k_d_lat = float(self.get_parameter('k_d_lat').value)
        self.ey_deadband = float(self.get_parameter('ey_deadband').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.max_omega_step = float(self.get_parameter('max_omega_step').value)

        self.k_lat_switch = float(self.get_parameter('k_lat_switch').value)
        self.k_yaw_switch = float(self.get_parameter('k_yaw_switch').value)
        self.max_switch_yaw = float(self.get_parameter('max_switch_yaw').value)
        self.max_angular_switch = float(self.get_parameter('max_angular_switch').value)
        self.switch_timeout_sec = float(self.get_parameter('switch_timeout_sec').value)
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
        self.ekf_x = 0.0
        self.ekf_y = 0.0
        self.ekf_yaw = 0.0
        self.ekf_speed = 0.0
        self.wheel_x = 0.0
        self.wheel_y = 0.0
        self.wheel_yaw = 0.0
        self.wheel_speed = 0.0
        self.has_wheel_odom = False
        self.imu_wz = 0.0
        self.imu_healthy = True
        self.prev_ey = 0.0
        self.prev_ey_ns = None
        self.dey_dt = 0.0
        self.prev_omega_cmd = 0.0

        self.d_target = 0.0
        self.switch_start_d = 0.0
        self.switch_start_psi = 0.0
        self.switch_saw_crossing = False
        self.saw_clear_after_switch = True
        self.switch_phase = 1
        self.switch_phase_start_ns = None
        self.run_start_x = 0.0
        self.run_start_y = 0.0
        self.run_start_yaw = 0.0
        self.run_origin_set = False
        self.start_time_ns = None
        self.switch_start_ns = None
        self.last_switch_done_ns = -10**12
        self.last_lane_msg_ns = None
        self.last_valid_lane_ns = None
        self.status_text = 'IDLE'

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lane_hint_pub = self.create_publisher(String, '/control/target_lane', 10)
        self.status_pub = self.create_publisher(String, '/control/status', 10)
        self.create_subscription(Vector3, '/lane/error', self.lane_cb, 10)
        self.create_subscription(Bool, '/obstacle/detected', self.obs_cb, 10)
        self.create_subscription(Range, '/tof/range', self.tof_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.create_subscription(Odometry, '/wheel/odom', self.wheel_odom_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, '/control/enable', self.enable_cb, 10)
        self.create_subscription(Float32, '/control/target_speed', self.speed_cb, 10)

        self.timer = self.create_timer(1.0 / 30.0, self.control_loop)  # 30 Hz
        self.get_logger().info(
            f'controller_node ready (task={self.task}, enable_motion={self.enable_motion}, '
            f'target_speed={self.target_speed:.2f} m/s, stop_on_lane_lost={self.stop_on_lane_lost})'
        )

    def enable_cb(self, msg: Bool):
        if msg.data:
            self.enable_motion = True
            self.state = 'LANE_FOLLOW_RIGHT'
            self.d_target = 0.0
            self.switch_start_ns = None
            self.last_switch_done_ns = -10**12
            self.saw_clear_after_switch = True
            self.start_time_ns = None
            self.run_start_x = self.current_x
            self.run_start_y = self.current_y
            self.run_start_yaw = self.current_yaw
            self.run_origin_set = self.has_odom
            self.last_valid_lane_ns = None
            self.prev_omega_cmd = 0.0
            self.status_text = f'STARTING TASK {self.task}'
            self.get_logger().info(
                f'START Task {self.task} (origin x={self.run_start_x:.2f}, '
                f'y={self.run_start_y:.2f}, yaw={math.degrees(self.run_start_yaw):.1f}deg)'
            )
        else:
            self.enable_motion = False
            self.prev_omega_cmd = 0.0
            self.status_text = 'STOPPED'
            self._publish_cmd(0.0, 0.0)
            self.get_logger().warning('STOP command received — motors halted!')

    def speed_cb(self, msg: Float32):
        val = clamp(float(msg.data), 0.10, 0.70)
        self.target_speed = val
        self.get_logger().info(f'Updated target_speed -> {self.target_speed:.2f} m/s')

    def lane_cb(self, msg: Vector3):
        now_ns = self.get_clock().now().nanoseconds
        self.lane_error = msg
        self.last_lane_msg_ns = now_ns
        if msg.z > 0.5:
            if self.prev_ey_ns is not None:
                dt = (now_ns - self.prev_ey_ns) * 1e-9
                if 0.02 <= dt <= 0.5:
                    raw_d = (float(msg.x) - self.prev_ey) / dt
                    self.dey_dt = 0.35 * clamp(raw_d, -1.0, 1.0) + 0.65 * self.dey_dt
            self.prev_ey = float(msg.x)
            self.prev_ey_ns = now_ns
            self.last_valid_lane_ns = now_ns
        else:
            self.dey_dt = 0.0
            self.prev_ey_ns = None

    def obs_cb(self, msg: Bool):
        self.obstacle_detected = msg.data

    def tof_cb(self, msg: Range):
        self.tof_range = msg.range

    def _select_active_odom(self):
        """Use EKF when IMU is healthy; fall back to /wheel/odom if MPU6050 is asleep/frozen."""
        if (not self.imu_healthy) and self.has_wheel_odom:
            self.current_x = self.wheel_x
            self.current_y = self.wheel_y
            self.current_yaw = self.wheel_yaw
            self.current_speed = self.wheel_speed
        else:
            self.current_x = self.ekf_x
            self.current_y = self.ekf_y
            self.current_yaw = self.ekf_yaw
            self.current_speed = self.ekf_speed

    def odom_cb(self, msg: Odometry):
        self.has_odom = True
        self.ekf_x = msg.pose.pose.position.x
        self.ekf_y = msg.pose.pose.position.y
        self.ekf_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.ekf_speed = msg.twist.twist.linear.x
        self._select_active_odom()

    def wheel_odom_cb(self, msg: Odometry):
        self.has_wheel_odom = True
        self.has_odom = True
        self.wheel_x = msg.pose.pose.position.x
        self.wheel_y = msg.pose.pose.position.y
        self.wheel_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.wheel_speed = msg.twist.twist.linear.x
        self._select_active_odom()

    def imu_cb(self, msg: Imu):
        # Guard against asleep/stuck MPU6050 returning raw zeros (|az| drops to ~0 instead of ~9.8)
        az_mag = abs(msg.linear_acceleration.z)
        if az_mag < 2.0:
            self.imu_healthy = False
            self.imu_wz = 0.0
            return
        self.imu_healthy = True
        # Low-pass filter gyro yaw-rate to remove chassis/motor vibration spikes
        self.imu_wz = 0.35 * float(msg.angular_velocity.z) + 0.65 * self.imu_wz

    def _lane_follow_cmd(self, target_v: float, now_ns: int):
        """Compute Stanley + IMU-damped lane centering command (with no-lane auto-stop)."""
        lane_msg_fresh = (
            self.last_lane_msg_ns is not None
            and (now_ns - self.last_lane_msg_ns) <= int(1.0 * 1e9)
        )
        if self.lane_error.z > 0.5 and lane_msg_fresh:
            e_y = self.lane_error.x
            e_psi = self.lane_error.y
            # Deadband around dead-center prevents micro-zigzag on straight runs
            if self.ey_deadband > 0.0 and abs(e_y) < self.ey_deadband:
                e_y = 0.0
            v_eff = max(abs(self.current_speed), target_v, 0.22)
            omega = (
                self.k_heading * e_psi
                + math.atan2(self.k_stanley * e_y, v_eff)
                + self.k_d_lat * self.dey_dt
                - self.k_yaw_rate * self.imu_wz
            )
            # Slow down gently when correcting lateral/heading offset so wheels never touch tape
            if abs(e_y) > 0.045 or abs(e_psi) > 0.18:
                v_cmd = min(target_v, 0.20)
            else:
                v_cmd = target_v
            self.status_text = 'RUNNING (LANE OK)'
        elif self.stop_on_lane_lost:
            # Real-hardware safety: if no black lane lines are visible (or lines ended), STOP & disarm!
            extra_grace = (
                0.35 if (self.task == 2 and (now_ns - self.last_switch_done_ns) < int(1.5 * 1e9))
                else 0.0
            )
            within_brief_grace = (
                self.last_valid_lane_ns is not None
                and (now_ns - self.last_valid_lane_ns)
                <= int((self.lane_lost_timeout_sec + extra_grace) * 1e9)
            )
            if within_brief_grace:
                # Hold straight using IMU/EKF heading so robot stays centered during brief camera/Wi-Fi drops
                yaw_err = normalize_angle(self.run_start_yaw - self.current_yaw) if self.imu_healthy else 0.0
                omega = clamp(self.k_heading * yaw_err - self.k_yaw_rate * self.imu_wz, -0.45, 0.45)
                v_cmd = min(target_v, 0.22)
                self.status_text = 'CAM FLICKER (IMU HOLD)'
            else:
                self.enable_motion = False
                self.status_text = 'STOPPED: NO LANE'
                self.get_logger().warning('No black lane lines visible — stopping robot!')
                return 0.0, 0.0
        else:
            # Simulation fallback heading hold using EKF + IMU until camera re-acquires tape
            omega = (
                self.k_heading * normalize_angle(0.0 - self.current_yaw)
                - self.k_yaw_rate * self.imu_wz
            )
            v_cmd = min(target_v, 0.25)
            self.status_text = 'RUNNING (IMU HOLD)'

        omega_lim = self.max_angular
        # Right after entering a new lane in Task 2, allow firmer steering to straighten quickly
        if self.task == 2 and (now_ns - self.last_switch_done_ns) < int(1.8 * 1e9):
            omega_lim = max(self.max_angular, self.max_angular_switch)
        omega_clamped = clamp(omega, -omega_lim, omega_lim)
        if self.max_omega_step > 0.0:
            step_lim = self.max_omega_step * (1.8 if omega_lim > self.max_angular else 1.0)
            delta = clamp(omega_clamped - self.prev_omega_cmd, -step_lim, step_lim)
            omega_clamped = self.prev_omega_cmd + delta
        self.prev_omega_cmd = omega_clamped
        return v_cmd, omega_clamped

    def _track_frame_pose(self):
        """Return (s_local, d_local, psi_local) relative to START pose (works at any IMU boot yaw!)."""
        dx = self.current_x - self.run_start_x
        dy = self.current_y - self.run_start_y
        c0 = math.cos(self.run_start_yaw)
        s0 = math.sin(self.run_start_yaw)
        s_local = dx * c0 + dy * s0
        d_local = -dx * s0 + dy * c0  # +left, -right relative to starting lane
        psi_local = normalize_angle(self.current_yaw - self.run_start_yaw)
        return s_local, d_local, psi_local

    def _lane_switch_cmd(self, direction: float, now_ns: int, d_local: float, psi_local: float):
        """
        3-phase vision-assisted 2-lane switch across the middle black tape (3-line track):
          direction = +1.0 (RIGHT -> LEFT), -1.0 (LEFT -> RIGHT)
          Phase 1 (Turn-in):   angle ~34 deg toward adjacent lane at controlled speed (0.22 m/s).
          Phase 2 (Cross):     drive diagonally across the middle black tape until camera sees the
                               crossing & new lane's 2 black lines (z>=1.5) OR lateral shift >= 0.28 m.
          Phase 3 (Straighten): counter-steer back parallel to the new lane; hand off to camera
                               the instant both black lines of the new lane are aligned (z>=1.5)
                               or heading returns near 0 deg.
        Returns (v_cmd, omega_cmd, done_bool).
        """
        v_sw = min(self.target_speed, self.switch_speed)  # controlled ~0.22 m/s
        max_yaw = 0.68      # ~39 deg: clean S-curve to reach full center of adjacent 0.40 m lane
        turn_omega = 0.72

        if self.switch_phase_start_ns is None:
            self.switch_phase_start_ns = now_ns
        phase_elapsed = (now_ns - self.switch_phase_start_ns) / 1e9
        sw_elapsed = (now_ns - self.switch_start_ns) / 1e9 if self.switch_start_ns else 0.0

        rel_psi = normalize_angle(psi_local - self.switch_start_psi)
        lat_moved = (d_local - self.switch_start_d) * direction

        # Detect crossing the middle black tape (2-line lock breaks while crossing the center tape)
        if sw_elapsed >= 0.30 and self.lane_error.z < 1.5:
            self.switch_saw_crossing = True

        both_lines_seen = (self.lane_error.z >= 1.5)
        obstacle_clear = (not self.obstacle_detected) and (self.tof_range > 1.05)

        # ---- Phase 1: Turn-in (~34 deg toward the adjacent lane) ----
        if self.switch_phase == 1:
            if (rel_psi * direction) >= max_yaw or phase_elapsed >= 1.25:
                self.switch_phase = 2
                self.switch_phase_start_ns = now_ns
                phase_elapsed = 0.0
            else:
                omega = direction * turn_omega - self.k_yaw_rate * self.imu_wz
                return v_sw, clamp(omega, -self.max_angular_switch, self.max_angular_switch), False

        # ---- Phase 2: Cross the middle black tape into the new lane ----
        if self.switch_phase == 2:
            crossed_by_vision = (
                self.switch_saw_crossing and both_lines_seen
                and obstacle_clear and phase_elapsed >= 0.65
            )
            crossed_by_odom = (lat_moved >= 0.36)
            crossed_by_cap = (phase_elapsed >= 2.25)
            if crossed_by_vision or crossed_by_odom or crossed_by_cap:
                self.switch_phase = 3
                self.switch_phase_start_ns = now_ns
                phase_elapsed = 0.0
            else:
                if self.imu_healthy or self.has_wheel_odom:
                    target_psi = direction * max_yaw
                    err = normalize_angle(target_psi - rel_psi)
                    omega = clamp(1.0 * err - self.k_yaw_rate * self.imu_wz, -0.25, 0.25)
                else:
                    omega = 0.0
                return v_sw, omega, False

        # ---- Phase 3: Straighten parallel to the new lane & hand off to camera ----
        v_straight = min(v_sw, 0.20)
        vision_locked = (
            both_lines_seen and obstacle_clear
            and abs(self.lane_error.y) < 0.22 and abs(self.lane_error.x) < 0.14
            and phase_elapsed >= 0.30
        )
        heading_straight = (
            (self.imu_healthy or self.has_wheel_odom)
            and (rel_psi * direction) <= 0.10
            and phase_elapsed >= 0.25
        )
        if vision_locked or heading_straight or phase_elapsed >= 1.35:
            return v_straight, 0.0, True

        omega = -direction * turn_omega - self.k_yaw_rate * self.imu_wz
        return v_straight, clamp(omega, -self.max_angular_switch, self.max_angular_switch), False

    def _publish_status(self, dist: float = 0.0):
        st = String()
        st.data = f'{self.status_text}|{dist:.2f}/{self.track_length:.2f}'
        self.status_pub.publish(st)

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
        dist_traveled = (
            math.hypot(self.current_x - self.run_start_x, self.current_y - self.run_start_y)
            if self.run_origin_set else 0.0
        )

        if not self.enable_motion:
            if not (self.status_text.startswith('STOPPED') or self.status_text == 'FINISHED'):
                self.status_text = 'IDLE'
            self._publish_status(dist_traveled)
            return

        if not self.has_odom:
            self.status_text = 'WAITING FOR ODOM'
            self._publish_cmd(0.0, 0.0)
            self._publish_status(0.0)
            return

        if not self.run_origin_set:
            self.run_start_x = self.current_x
            self.run_start_y = self.current_y
            self.run_start_yaw = self.current_yaw
            self.run_origin_set = True
            dist_traveled = 0.0

        now_ns = self.get_clock().now().nanoseconds
        if self.start_time_ns is None:
            self.start_time_ns = now_ns
            self.get_logger().info(f'Started Task {self.task} run!')

        if self.state == 'FINISHED':
            self.status_text = 'FINISHED'
            self._publish_cmd(0.0, 0.0)
            self._publish_status(dist_traveled)
            return

        # Finish line check (skipped if track_length <= 0.0 -> stop when black lines end)
        if self.track_length > 0.0 and dist_traveled >= self.track_length:
            elapsed = (now_ns - self.start_time_ns) / 1e9
            self.state = 'FINISHED'
            self.enable_motion = False
            self.status_text = 'FINISHED'
            self._publish_cmd(0.0, 0.0)
            self._publish_status(dist_traveled)
            self.get_logger().info(
                f'TASK {self.task} FINISHED at dist={dist_traveled:.2f} m in {elapsed:.2f} s!'
            )
            return

        # ---------------- Task 1: Single-Lane Following ----------------
        if self.task == 1:
            v_cmd, omega_cmd = self._lane_follow_cmd(self.target_speed, now_ns)
            self._publish_cmd(v_cmd, omega_cmd)
            self._publish_status(dist_traveled)
            return

        # ---------------- Task 2: Reactive Multi-Obstacle Two-Lane Avoidance ----------
        # Works for ANY number of obstacles (1, 2, 3, ...) at ANY distances!
        # Always switches Right <-> Left when ToF detects obstacle < 1.0 m,
        # and stops automatically when the black track lines end.
        _, d_local, psi_local = self._track_frame_pose()
        since_switch_sec = (now_ns - self.last_switch_done_ns) / 1e9
        if not self.obstacle_detected:
            self.saw_clear_after_switch = True
        can_switch = (
            self.obstacle_detected
            and since_switch_sec >= self.switch_cooldown_sec
            and (self.saw_clear_after_switch or since_switch_sec >= 1.2)
        )

        if self.state == 'LANE_FOLLOW_RIGHT':
            # Slowly align track heading reference when centered & straight on the lane
            if self.lane_error.z > 0.5 and abs(self.lane_error.x) < 0.04 and abs(self.lane_error.y) < 0.07:
                self.run_start_yaw = normalize_angle(
                    self.run_start_yaw + 0.04 * normalize_angle(self.current_yaw - self.run_start_yaw)
                )
            if can_switch:
                self.d_target = d_local + self.lane_width
                self.switch_start_d = d_local
                self.switch_start_psi = psi_local
                self.switch_saw_crossing = False
                self.switch_phase = 1
                self.switch_phase_start_ns = now_ns
                self.switch_start_ns = now_ns
                self.state = 'SWITCH_TO_LEFT'
                self.status_text = 'T2: SWITCH -> LEFT (P1)'
                self.get_logger().warning(
                    f'Obstacle in RIGHT lane (tof={self.tof_range:.2f} m, imu_ok={self.imu_healthy}) '
                    f'-> SWITCH_TO_LEFT'
                )
                v_cmd, omega_cmd, _ = self._lane_switch_cmd(+1.0, now_ns, d_local, psi_local)
            else:
                v_cmd, omega_cmd = self._lane_follow_cmd(self.target_speed, now_ns)
                if self.status_text.startswith('RUNNING'):
                    self.status_text = 'T2: RIGHT LANE'

        elif self.state == 'SWITCH_TO_LEFT':
            sw_elapsed = (now_ns - self.switch_start_ns) / 1e9 if self.switch_start_ns else 0.0
            v_cmd, omega_cmd, sw_done = self._lane_switch_cmd(+1.0, now_ns, d_local, psi_local)
            self.status_text = f'T2: SWITCH -> LEFT (P{self.switch_phase})'
            if sw_done:
                self.state = 'LANE_FOLLOW_LEFT'
                self.last_switch_done_ns = now_ns
                self.saw_clear_after_switch = (not self.obstacle_detected)
                self.last_valid_lane_ns = now_ns
                self.prev_omega_cmd = 0.0
                self.get_logger().info(
                    f'Entered LEFT lane in {sw_elapsed:.1f}s (crossed={self.switch_saw_crossing}, '
                    f'z={self.lane_error.z:.0f}) -> locking camera onto LEFT lane'
                )
                v_cmd, omega_cmd = self._lane_follow_cmd(self.target_speed, now_ns)

        elif self.state == 'LANE_FOLLOW_LEFT':
            if self.lane_error.z > 0.5 and abs(self.lane_error.x) < 0.04 and abs(self.lane_error.y) < 0.07:
                self.run_start_yaw = normalize_angle(
                    self.run_start_yaw + 0.04 * normalize_angle(self.current_yaw - self.run_start_yaw)
                )
            if can_switch:
                self.d_target = d_local - self.lane_width
                self.switch_start_d = d_local
                self.switch_start_psi = psi_local
                self.switch_saw_crossing = False
                self.switch_phase = 1
                self.switch_phase_start_ns = now_ns
                self.switch_start_ns = now_ns
                self.state = 'SWITCH_TO_RIGHT'
                self.status_text = 'T2: SWITCH -> RIGHT (P1)'
                self.get_logger().warning(
                    f'Obstacle in LEFT lane (tof={self.tof_range:.2f} m, imu_ok={self.imu_healthy}) '
                    f'-> SWITCH_TO_RIGHT'
                )
                v_cmd, omega_cmd, _ = self._lane_switch_cmd(-1.0, now_ns, d_local, psi_local)
            else:
                v_cmd, omega_cmd = self._lane_follow_cmd(self.target_speed, now_ns)
                if self.status_text.startswith('RUNNING'):
                    self.status_text = 'T2: LEFT LANE'

        elif self.state == 'SWITCH_TO_RIGHT':
            sw_elapsed = (now_ns - self.switch_start_ns) / 1e9 if self.switch_start_ns else 0.0
            v_cmd, omega_cmd, sw_done = self._lane_switch_cmd(-1.0, now_ns, d_local, psi_local)
            self.status_text = f'T2: SWITCH -> RIGHT (P{self.switch_phase})'
            if sw_done:
                self.state = 'LANE_FOLLOW_RIGHT'
                self.last_switch_done_ns = now_ns
                self.saw_clear_after_switch = (not self.obstacle_detected)
                self.last_valid_lane_ns = now_ns
                self.prev_omega_cmd = 0.0
                self.get_logger().info(
                    f'Returned to RIGHT lane in {sw_elapsed:.1f}s (crossed={self.switch_saw_crossing}, '
                    f'z={self.lane_error.z:.0f}) -> locking camera onto RIGHT lane'
                )
                v_cmd, omega_cmd = self._lane_follow_cmd(self.target_speed, now_ns)

        else:
            self.state = 'LANE_FOLLOW_RIGHT'
            v_cmd, omega_cmd = self._lane_follow_cmd(self.target_speed, now_ns)

        self._publish_cmd(v_cmd, omega_cmd)
        self._publish_status(dist_traveled)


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
