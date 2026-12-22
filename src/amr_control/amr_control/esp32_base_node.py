"""
esp32_base_node (ROS 2 <-> ESP32 Wi-Fi UDP Hardware Bridge)

Connects to firmware/esp32_motor_driver/esp32_motor_driver.ino over UDP port 4210
using the exact same Sim-to-Real ROS 2 topic contract as Gazebo:

Subscribes:
  /cmd_vel      (geometry_msgs/Twist)

Publishes:
  /wheel/odom   (nav_msgs/Odometry)     from Hiwonder GA25-370 wheel encoders
  /imu/data     (sensor_msgs/Imu)       from MPU6050 IMU
  /joint_states (sensor_msgs/JointState) wheel angles for RViz2 Digital Twin
"""
import math
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, Range


class Esp32BaseNode(Node):

    def __init__(self):
        super().__init__('esp32_base_node')

        self.declare_parameter('esp32_ip', '255.255.255.255')
        self.declare_parameter('esp32_port', 4210)
        self.declare_parameter('wheel_radius', 0.040)         # m (80 mm wheel)
        self.declare_parameter('wheel_separation', 0.244)     # m (244 mm track)
        self.declare_parameter('ticks_per_rev', 1496.0)       # 11 PPR * 4 * 34 gearbox
        self.declare_parameter('hiwonder_tick_period', 0.01)  # Hiwonder fixed-speed = pulses/10ms
        self.declare_parameter('max_hiwonder_speed', 50)      # Hiwonder driver limit [-50..50]
        self.declare_parameter('cmd_timeout_sec', 0.5)

        self.esp32_ip = str(self.get_parameter('esp32_ip').value).strip()
        self.esp32_port = int(self.get_parameter('esp32_port').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)
        self.ticks_per_rev = float(self.get_parameter('ticks_per_rev').value)
        self.tick_period = float(self.get_parameter('hiwonder_tick_period').value)
        self.max_hw_speed = int(self.get_parameter('max_hiwonder_speed').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)

        self.rad_per_tick = (2.0 * math.pi) / self.ticks_per_rev
        self.m_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev

        # Dead-reckoning odometry state (from wheel encoders)
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.left_angle = 0.0
        self.right_angle = 0.0

        self._lock = threading.Lock()
        self._target_v = 0.0
        self._target_w = 0.0
        self._last_cmd_rx = 0.0
        self._esp32_addr = None
        self._stop_event = threading.Event()
        self._last_bat_warn = 0.0

        # UDP socket (supports broadcast auto-discovery when esp32_ip == 255.255.255.255)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.settimeout(0.1)
        self.sock.bind(('0.0.0.0', 0))

        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 20)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 50)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 20)
        self.tof_pub = self.create_publisher(Range, '/tof/range', 25)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)

        self._rx_thread = threading.Thread(target=self._udp_rx_loop, daemon=True)
        self._rx_thread.start()

        self.tx_timer = self.create_timer(0.05, self._tx_loop)  # 20 Hz command + keepalive
        self.get_logger().info(
            f'esp32_base_node ready (target={self.esp32_ip}:{self.esp32_port}, '
            f'r={self.wheel_radius:.3f}m, L={self.wheel_sep:.3f}m, '
            f'ticks/rev={self.ticks_per_rev:.0f})'
        )

    def cmd_cb(self, msg: Twist):
        with self._lock:
            self._target_v = float(msg.linear.x)
            self._target_w = float(msg.angular.z)
            self._last_cmd_rx = time.monotonic()

    def _send_udp(self, text: str):
        addr = self._esp32_addr or (self.esp32_ip, self.esp32_port)
        try:
            self.sock.sendto(text.encode('ascii'), addr)
        except OSError as exc:
            self.get_logger().warning(f'UDP send error: {exc}')

    def _tx_loop(self):
        if self._esp32_addr is None:
            self._send_udp('PING')
            return

        with self._lock:
            if time.monotonic() - self._last_cmd_rx > self.cmd_timeout:
                v, w = 0.0, 0.0
            else:
                v, w = self._target_v, self._target_w

        v_l = v - 0.5 * w * self.wheel_sep
        v_r = v + 0.5 * w * self.wheel_sep

        # Convert m/s -> Hiwonder pulses per 10 ms
        cmd_l = int(round((v_l / self.m_per_tick) * self.tick_period))
        cmd_r = int(round((v_r / self.m_per_tick) * self.tick_period))
        cmd_l = max(-self.max_hw_speed, min(self.max_hw_speed, cmd_l))
        cmd_r = max(-self.max_hw_speed, min(self.max_hw_speed, cmd_r))

        self._send_udp(f'M {cmd_l} {cmd_r}')

    def _udp_rx_loop(self):
        while not self._stop_event.is_set():
            try:
                data, addr = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break

            line = data.decode('ascii', errors='ignore').strip()
            if self._esp32_addr is None:
                self._esp32_addr = (addr[0], self.esp32_port)
                self.get_logger().info(f'Connected to ESP32 base at {addr[0]}:{self.esp32_port}')

            if line.startswith('T '):
                self._handle_telemetry(line)

    def _handle_telemetry(self, line: str):
        parts = line.split()
        if len(parts) < 13:
            return
        try:
            dt = max(0.001, float(parts[2]) * 0.001)
            d_left = int(parts[3])
            d_right = int(parts[4])
            ax, ay, az = float(parts[5]), float(parts[6]), float(parts[7])
            gx, gy, gz = float(parts[8]), float(parts[9]), float(parts[10])
            imu_yaw = float(parts[11])
            bat_mv = int(parts[12])
            tof_mm = int(parts[13]) if len(parts) >= 14 else -1
        except ValueError:
            return

        now = self.get_clock().now().to_msg()

        # 1) Differential drive encoder odometry
        ds_l = d_left * self.m_per_tick
        ds_r = d_right * self.m_per_tick
        ds = 0.5 * (ds_l + ds_r)
        dyaw = (ds_r - ds_l) / self.wheel_sep

        yaw_mid = self.odom_yaw + 0.5 * dyaw
        self.odom_x += ds * math.cos(yaw_mid)
        self.odom_y += ds * math.sin(yaw_mid)
        self.odom_yaw = math.atan2(
            math.sin(self.odom_yaw + dyaw), math.cos(self.odom_yaw + dyaw)
        )

        self.left_angle += d_left * self.rad_per_tick
        self.right_angle += d_right * self.rad_per_tick

        vx = ds / dt
        vyaw = dyaw / dt

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation.z = math.sin(0.5 * self.odom_yaw)
        odom.pose.pose.orientation.w = math.cos(0.5 * self.odom_yaw)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = vyaw
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[35] = 0.03
        self.odom_pub.publish(odom)

        # 2) MPU6050 IMU message
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'imu_link'
        imu.orientation.z = math.sin(0.5 * imu_yaw)
        imu.orientation.w = math.cos(0.5 * imu_yaw)
        imu.orientation_covariance[8] = 0.01
        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz
        imu.angular_velocity_covariance[8] = 0.002
        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az
        imu.linear_acceleration_covariance[0] = 0.02
        imu.linear_acceleration_covariance[4] = 0.02
        imu.linear_acceleration_covariance[8] = 0.02
        self.imu_pub.publish(imu)

        # 3) Wheel joint angles for RViz2 robot model
        js = JointState()
        js.header.stamp = now
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [self.left_angle, self.right_angle]
        self.joint_pub.publish(js)

        # 4) TOF400F laser range (when connected on Serial2)
        if tof_mm != -999:
            rng = Range()
            rng.header.stamp = now
            rng.header.frame_id = 'tof_link'
            rng.radiation_type = Range.INFRARED
            rng.field_of_view = math.radians(27.0)
            rng.min_range = 0.02
            rng.max_range = 4.0
            rng.range = (tof_mm / 1000.0) if 20 <= tof_mm <= 4000 else float('inf')
            self.tof_pub.publish(rng)

        if 1000 < bat_mv < 10500 and (time.monotonic() - self._last_bat_warn > 10.0):
            self._last_bat_warn = time.monotonic()
            self.get_logger().warning(f'Low battery voltage: {bat_mv / 1000.0:.2f} V')

    def destroy_node(self):
        self._stop_event.set()
        self._send_udp('STOP')
        try:
            self.sock.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32BaseNode()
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
