#!/usr/bin/env python3
"""
wheel_odom_node (Real Hardware Wheel Odometry & Joint States Bridge)

Subscribes:
  /wheel/ticks (geometry_msgs/Vector3: x=left_ticks, y=right_ticks, z=battery_volts)

Publishes:
  /wheel/odom   (nav_msgs/Odometry, frame_id='odom', child_frame_id='base_footprint')
  /joint_states (sensor_msgs/JointState, left_wheel_joint & right_wheel_joint for RViz)
"""
import math

import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class WheelOdomNode(Node):

    def __init__(self):
        super().__init__('wheel_odom_node')

        self.declare_parameter('wheel_radius', 0.040)
        self.declare_parameter('wheel_separation', 0.244)
        self.declare_parameter('ticks_per_rev', 1496.0)
        self.declare_parameter('left_enc_sign', 1.0)
        self.declare_parameter('right_enc_sign', 1.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)
        self.ticks_per_rev = max(1.0, float(self.get_parameter('ticks_per_rev').value))
        self.left_sign = float(self.get_parameter('left_enc_sign').value)
        self.right_sign = float(self.get_parameter('right_enc_sign').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        self.rad_per_tick = (2.0 * math.pi) / self.ticks_per_rev
        self.m_per_tick = self.rad_per_tick * self.wheel_radius

        self.initialized = False
        self.prev_left = 0.0
        self.prev_right = 0.0
        self.prev_time_ns = 0

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_angle = 0.0
        self.right_angle = 0.0

        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(Vector3, '/wheel/ticks', self.ticks_cb, qos_profile_sensor_data)

        self.get_logger().info(
            f'wheel_odom_node ready (r={self.wheel_radius:.3f} m, L={self.wheel_sep:.3f} m, '
            f'ticks_per_rev={self.ticks_per_rev:.1f})'
        )

    def ticks_cb(self, msg: Vector3):
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        stamp = now.to_msg()

        left_ticks = float(msg.x) * self.left_sign
        right_ticks = float(msg.y) * self.right_sign

        if not self.initialized:
            self.prev_left = left_ticks
            self.prev_right = right_ticks
            self.prev_time_ns = now_ns
            self.initialized = True
            vx = 0.0
            vyaw = 0.0
        else:
            dt = (now_ns - self.prev_time_ns) * 1e-9
            dl_ticks = left_ticks - self.prev_left
            dr_ticks = right_ticks - self.prev_right

            self.prev_left = left_ticks
            self.prev_right = right_ticks
            self.prev_time_ns = now_ns

            # Guard against huge jumps if ESP32 resets while running
            if abs(dl_ticks) > 20000 or abs(dr_ticks) > 20000 or dt <= 1e-4 or dt > 1.0:
                dl_ticks = 0.0
                dr_ticks = 0.0
                dt = max(dt, 0.04)

            dl = dl_ticks * self.m_per_tick
            dr = dr_ticks * self.m_per_tick
            ds = 0.5 * (dl + dr)
            dtheta = (dr - dl) / self.wheel_sep

            mid_yaw = self.yaw + 0.5 * dtheta
            self.x += ds * math.cos(mid_yaw)
            self.y += ds * math.sin(mid_yaw)
            self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))

            self.left_angle += dl_ticks * self.rad_per_tick
            self.right_angle += dr_ticks * self.rad_per_tick

            vx = ds / dt
            vyaw = dtheta / dt

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(0.5 * self.yaw)
        odom.pose.pose.orientation.w = math.cos(0.5 * self.yaw)
        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.05

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = vyaw
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.01
        odom.twist.covariance[35] = 0.05

        self.odom_pub.publish(odom)

        js = JointState()
        js.header.stamp = stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [self.left_angle, self.right_angle]
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdomNode()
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
