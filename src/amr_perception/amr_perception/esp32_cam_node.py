"""
esp32_cam_node (Real Hardware Camera Bridge for ESP32-CAM / IP Webcam)

Reads an HTTP MJPEG video stream from the ESP32-CAM (e.g. http://<IP>:81/stream)
using a low-latency socket reader (or a USB webcam index "0" via OpenCV), and
publishes standard ROS 2 camera topics so the exact same OpenCV lane_detector_node
works identically in Simulation and Hardware.

Publishes:
  /camera/image_raw   (sensor_msgs/Image)
  /camera/camera_info (sensor_msgs/CameraInfo)
"""
import math
import threading
import time
import urllib.request

import cv2
from cv_bridge import CvBridge
import numpy as np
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
        self._lock = threading.Lock()
        self._latest_frame = None
        self._new_frame = False
        self._stop_event = threading.Event()

        self.img_pub = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)

        self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_thread.start()

        self.timer = self.create_timer(1.0 / rate_hz, self.timer_cb)
        self.get_logger().info(
            f'esp32_cam_node started (url={self.stream_url}, {self.width}x{self.height})'
        )

    def _store_frame(self, frame):
        with self._lock:
            self._latest_frame = frame
            self._new_frame = True

    def _reader_loop(self):
        if self.stream_url.isdigit():
            self._read_usb_camera(int(self.stream_url))
        else:
            self._read_http_mjpeg()

    def _read_usb_camera(self, index: int):
        while not self._stop_event.is_set():
            cap = cv2.VideoCapture(index)
            if not cap.isOpened():
                self.get_logger().warning(f'Waiting for USB camera {index}...')
                time.sleep(2.0)
                continue
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.get_logger().info(f'Connected to USB camera {index}')
            while not self._stop_event.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    break
                self._store_frame(frame)
            cap.release()
            time.sleep(1.0)

    def _read_http_mjpeg(self):
        while not self._stop_event.is_set():
            try:
                req = urllib.request.urlopen(self.stream_url, timeout=5.0)
                self.get_logger().info(f'Connected to camera stream: {self.stream_url}')
                buf = b''
                while not self._stop_event.is_set():
                    chunk = req.read(1024)
                    if not chunk:
                        break
                    buf += chunk
                    # Always decode the newest complete JPEG frame in buffer
                    end = buf.rfind(b'\xff\xd9')
                    if end != -1:
                        start = buf.rfind(b'\xff\xd8', 0, end)
                        if start != -1:
                            jpg = buf[start:end + 2]
                            frame = cv2.imdecode(
                                np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR
                            )
                            if frame is not None:
                                self._store_frame(frame)
                        buf = buf[end + 2:]
                    if len(buf) > 500000:
                        buf = b''
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warning(
                        f'Waiting for ESP32-CAM stream at {self.stream_url} ({exc})'
                    )
                    time.sleep(0.5)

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
        with self._lock:
            if not self._new_frame or self._latest_frame is None:
                return
            frame = self._latest_frame.copy()
            self._new_frame = False

        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height))

        stamp = self.get_clock().now().to_msg()
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.frame_id

        self.img_pub.publish(img_msg)
        self.info_pub.publish(self._build_camera_info(stamp, self.width, self.height))

    def destroy_node(self):
        self._stop_event.set()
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
