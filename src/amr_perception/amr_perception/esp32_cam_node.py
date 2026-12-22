"""
esp32_cam_node (Real Hardware Camera Bridge for ESP32-CAM / IP Webcam)

Reads an HTTP MJPEG video stream from the ESP32-CAM (e.g. http://<IP>:81/stream)
or a USB webcam index ("0"), and publishes standard ROS 2 camera topics so the
exact same OpenCV lane_detector_node works identically in Simulation and Hardware.

Publishes:
  /camera/image_raw   (sensor_msgs/Image)
  /camera/camera_info (sensor_msgs/CameraInfo)
"""
import math
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class Esp32CamNode(Node):

    def __init__(self):
        super().__init__('esp32_cam_node')

        self.declare_parameter('stream_url', 'http://192.168.4.1:81/stream')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('hfov', 1.1345)          # ~65 deg standard OV2640 lens
        self.declare_parameter('frame_id', 'camera_optical_link')
        self.declare_parameter('rate_hz', 20.0)

        self.stream_url = str(self.get_parameter('stream_url').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.hfov = float(self.get_parameter('hfov').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        rate_hz = max(1.0, float(self.get_parameter('rate_hz').value))

        self.bridge = CvBridge()
        self.cap = None
        self.last_warn_time = 0.0

        self.img_pub = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)

        self.timer = self.create_timer(1.0 / rate_hz, self.timer_cb)
        self.get_logger().info(
            f'esp32_cam_node started (url={self.stream_url}, {self.width}x{self.height})'
        )

    def _open_stream(self):
        source = int(self.stream_url) if self.stream_url.isdigit() else self.stream_url
        cap = cv2.VideoCapture(source)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.get_logger().info(f'Connected to camera stream: {self.stream_url}')
            return cap
        cap.release()
        return None

    def _build_camera_info(self, stamp, w: int, h: int) -> CameraInfo:
        fx = (w / 2.0) / math.tan(self.hfov / 2.0)
        fy = fx
        cx = w / 2.0
        cy = h / 2.0

        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = w
        info.height = h
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def timer_cb(self):
        if self.cap is None or not self.cap.isOpened():
            now = time.monotonic()
            if now - self.last_warn_time >= 3.0:
                self.last_warn_time = now
                self.cap = self._open_stream()
                if self.cap is None:
                    self.get_logger().warning(
                        f'Waiting for ESP32-CAM stream at {self.stream_url} ...'
                    )
            return

        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.get_logger().warning('Camera frame read failed; reconnecting...')
            self.cap.release()
            self.cap = None
            return

        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height))

        stamp = self.get_clock().now().to_msg()
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.frame_id

        self.img_pub.publish(img_msg)
        self.info_pub.publish(self._build_camera_info(stamp, self.width, self.height))

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32CamNode()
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
