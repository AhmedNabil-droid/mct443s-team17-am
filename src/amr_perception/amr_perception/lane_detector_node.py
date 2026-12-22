"""
lane_detector_node (Computer Vision Lane Detection using OpenCV + IPM)

Subscribes:
  /camera/image_raw   (sensor_msgs/Image)
  /camera/camera_info (sensor_msgs/CameraInfo, optional for intrinsics)

Publishes:
  /lane/error         (geometry_msgs/Vector3)
      x = cross-track error e_y [m] (>0 means lane center is to the LEFT -> steer LEFT)
      y = heading error e_psi [rad] (>0 means lane points LEFT -> steer LEFT)
      z = 1.0 if valid lane detected, 0.0 otherwise
  /lane/debug_image   (sensor_msgs/Image) annotated camera frame for visualization
"""
import math

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


class LaneDetectorNode(Node):

    def __init__(self):
        super().__init__('lane_detector_node')

        # Camera mounting & track geometry (matches amr_robot.urdf.xacro + track.sdf)
        self.declare_parameter('camera_height', 0.230)   # m above ground
        self.declare_parameter('camera_pitch', 0.55)       # rad downward tilt
        self.declare_parameter('camera_x', 0.140)          # m ahead of base_link
        self.declare_parameter('default_hfov', 1.1345)     # rad (~65 deg)
        self.declare_parameter('lane_width', 0.40)         # m
        self.declare_parameter('black_threshold', 95)      # max RGB intensity for black tape
        self.declare_parameter('lookahead_x', 0.20)        # m ahead of axle for e_y evaluation
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('require_both_lines', False)

        self.cam_h = float(self.get_parameter('camera_height').value)
        self.cam_pitch = float(self.get_parameter('camera_pitch').value)
        self.cam_x = float(self.get_parameter('camera_x').value)
        self.default_hfov = float(self.get_parameter('default_hfov').value)
        self.lane_width = float(self.get_parameter('lane_width').value)
        self.black_thresh = int(self.get_parameter('black_threshold').value)
        self.lookahead_x = float(self.get_parameter('lookahead_x').value)
        self.publish_debug = bool(self.get_parameter('publish_debug').value)
        self.require_both_lines = bool(self.get_parameter('require_both_lines').value)

        self.sin_p = math.sin(self.cam_pitch)
        self.cos_p = math.cos(self.cam_pitch)

        # Intrinsics (updated from /camera/camera_info when available)
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.bridge = CvBridge()
        self.last_valid_ey = 0.0
        self.last_valid_epsi = 0.0
        self.target_lane = 'AUTO'  # 'AUTO' | 'RIGHT' | 'LEFT'

        self.pub = self.create_publisher(Vector3, '/lane/error', 10)
        self.debug_pub = self.create_publisher(Image, '/lane/debug_image', 10)

        self.create_subscription(
            CameraInfo, '/camera/camera_info', self.info_cb, qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera/image_raw', self.image_cb, qos_profile_sensor_data)
        self.create_subscription(
            String, '/control/target_lane', self.target_lane_cb, 10)

        self.get_logger().info(
            f'lane_detector_node ready (OpenCV IPM, thresh={self.black_thresh}, '
            f'lane_width={self.lane_width:.2f} m)'
        )

    def target_lane_cb(self, msg: String):
        val = msg.data.strip().upper()
        if val in ('AUTO', 'RIGHT', 'LEFT'):
            self.target_lane = val

    def info_cb(self, msg: CameraInfo):
        if len(msg.k) >= 6 and msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.fx = float(msg.k[0])
            self.cx = float(msg.k[2])
            self.fy = float(msg.k[4])
            self.cy = float(msg.k[5])

    def _get_intrinsics(self, width: int, height: int):
        if self.fx is not None and self.fy is not None:
            return self.fx, self.fy, self.cx, self.cy
        fx = (width / 2.0) / math.tan(self.default_hfov / 2.0)
        return fx, fx, width / 2.0, height / 2.0

    def _pixel_to_ground(self, u: float, v: float, fx: float, fy: float, cx: float, cy: float):
        """Project pixel (u, v) onto ground plane (z = 0) in base_link frame."""
        xn = (u - cx) / fx
        yn = (v - cy) / fy
        denom = self.sin_p + yn * self.cos_p
        if denom <= 0.05:
            return None
        t = self.cam_h / denom
        x_g = self.cam_x + t * (self.cos_p - yn * self.sin_p)
        y_g = -t * xn
        return x_g, y_g, t

    def _detect_tape_stripes_row(self, binary_row: np.ndarray, v: int,
                                 fx: float, fy: float, cx: float, cy: float):
        """Return ground (x_g, y_g) and pixel u centers for valid tape runs in one row."""
        yn = (v - cy) / fy
        denom = self.sin_p + yn * self.cos_p
        if denom <= 0.05:
            return None, []
        t = self.cam_h / denom
        x_g = self.cam_x + t * (self.cos_p - yn * self.sin_p)
        if not (0.20 <= x_g <= 1.60):
            return None, []

        m_per_px = t / fx
        padded = np.concatenate(([0], binary_row, [0]))
        diffs = np.diff(padded.astype(np.int8))
        starts = np.where(diffs == 1)[0]
        ends = np.where(diffs == -1)[0]

        stripes = []
        for s, e in zip(starts, ends):
            width_m = (e - s) * m_per_px
            if 0.008 <= width_m <= 0.080:
                u_c = 0.5 * (s + e - 1)
                y_g = -t * ((u_c - cx) / fx)
                stripes.append((u_c, y_g))
        # Sort right-to-left (ascending y_g)
        stripes.sort(key=lambda item: item[1])
        return x_g, stripes

    @staticmethod
    def _fit_trimmed_line(xs: np.ndarray, ys: np.ndarray):
        """Fit y = slope * x + intercept with one MAD-style outlier rejection pass."""
        if len(xs) < 2:
            return 0.0, float(np.median(ys))
        slope, intercept = np.polyfit(xs, ys, 1)
        if len(xs) >= 5:
            residuals = np.abs(ys - (slope * xs + intercept))
            inliers = residuals <= max(0.04, 2.0 * float(np.median(residuals)))
            if np.sum(inliers) >= 3:
                slope, intercept = np.polyfit(xs[inliers], ys[inliers], 1)
        return float(slope), float(intercept)

    def image_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warning(f'cv_bridge conversion failed: {exc}')
            return

        h, w = frame.shape[:2]
        fx, fy, cx, cy = self._get_intrinsics(w, h)

        # Black electrical tape has low intensity across ALL R, G, B channels,
        # which cleanly separates it from green/orange markers and brown obstacles.
        max_rgb = np.max(frame, axis=2)
        dark_mask = (max_rgb < self.black_thresh).astype(np.uint8)

        # Clean tiny 1-2px noise
        kernel = np.ones((3, 3), np.uint8)
        dark_mask = cv2.morphologyEx(dark_mask, cv2.MORPH_OPEN, kernel)

        v_start = int(0.30 * h)
        v_end = int(0.95 * h)
        row_step = 4

        pair_xs, pair_ys = [], []
        single_pts = []  # (x_g, y_g, u_c, v)
        debug_pairs = []

        min_w = 0.70 * self.lane_width  # 0.28 m
        max_w = 1.30 * self.lane_width  # 0.52 m

        row_candidates = []
        for v in range(v_start, v_end, row_step):
            x_g, stripes = self._detect_tape_stripes_row(
                dark_mask[v], v, fx, fy, cx, cy)
            if x_g is None or not stripes:
                continue

            for u_c, y_g in stripes:
                single_pts.append((x_g, y_g, u_c, v))

            if len(stripes) >= 2:
                # Collect all adjacent pairs matching ~lane_width (sorted right-to-left)
                row_pairs = []
                for i in range(len(stripes) - 1):
                    u_r, y_r = stripes[i]
                    u_l, y_l = stripes[i + 1]
                    width = y_l - y_r
                    if min_w <= width <= max_w:
                        y_mid = 0.5 * (y_l + y_r)
                        row_pairs.append((y_mid, u_r, u_l))
                if row_pairs:
                    row_candidates.append((v, x_g, row_pairs))

        # Select one consistent lane across rows (never mix left & right lanes)
        ref_y_mid = None
        for v, x_g, row_pairs in reversed(row_candidates):  # bottom-up (nearest first)
            if len(row_pairs) >= 2 and self.target_lane == 'RIGHT':
                chosen = row_pairs[0]
            elif len(row_pairs) >= 2 and self.target_lane == 'LEFT':
                chosen = row_pairs[-1]
            elif ref_y_mid is not None:
                chosen = min(row_pairs, key=lambda p: abs(p[0] - ref_y_mid))
            else:
                chosen = min(row_pairs, key=lambda p: abs(p[0]))
            y_mid, u_r, u_l = chosen
            if ref_y_mid is None or abs(y_mid - ref_y_mid) <= 0.14:
                ref_y_mid = y_mid
                pair_xs.append(x_g)
                pair_ys.append(y_mid)
                debug_pairs.append((v, u_r, u_l, 0.5 * (u_r + u_l)))

        err = Vector3()
        if len(pair_xs) >= 3:
            xs_arr = np.asarray(pair_xs, dtype=np.float64)
            ys_arr = np.asarray(pair_ys, dtype=np.float64)
            slope, intercept = self._fit_trimmed_line(xs_arr, ys_arr)
            e_y = intercept + slope * self.lookahead_x
            e_psi = math.atan(slope)
            valid = 1.0
            self.last_valid_ey = e_y
            self.last_valid_epsi = e_psi
        elif (not self.require_both_lines) and len(single_pts) >= 4:
            # Fallback if only one lane boundary is inside the camera FOV
            pts_arr = np.asarray([(p[0], p[1]) for p in single_pts], dtype=np.float64)
            left_pts = pts_arr[pts_arr[:, 1] >= 0.0]
            right_pts = pts_arr[pts_arr[:, 1] < 0.0]
            if len(left_pts) >= len(right_pts) and len(left_pts) >= 3:
                slope, intercept = self._fit_trimmed_line(left_pts[:, 0], left_pts[:, 1])
                e_y = (intercept - 0.5 * self.lane_width) + slope * self.lookahead_x
                e_psi = math.atan(slope)
                valid = 1.0
            elif len(right_pts) >= 3:
                slope, intercept = self._fit_trimmed_line(right_pts[:, 0], right_pts[:, 1])
                e_y = (intercept + 0.5 * self.lane_width) + slope * self.lookahead_x
                e_psi = math.atan(slope)
                valid = 1.0
            else:
                e_y, e_psi, valid = 0.0, 0.0, 0.0
        else:
            e_y, e_psi, valid = 0.0, 0.0, 0.0

        err.x = float(e_y)
        err.y = float(e_psi)
        err.z = float(valid)
        self.pub.publish(err)

        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
            dbg = frame.copy()
            for _, _, u_c, v in single_pts:
                cv2.circle(dbg, (int(u_c), int(v)), 2, (255, 160, 0), -1)
            for v, u_r, u_l, u_m in debug_pairs:
                cv2.circle(dbg, (int(u_r), int(v)), 3, (0, 255, 0), -1)
                cv2.circle(dbg, (int(u_l), int(v)), 3, (0, 255, 0), -1)
                cv2.circle(dbg, (int(u_m), int(v)), 3, (0, 255, 255), -1)
            cv2.line(dbg, (int(cx), v_start), (int(cx), v_end), (120, 120, 120), 1)
            status = 'OK' if valid > 0.5 else 'LOST'
            cv2.putText(
                dbg,
                f'Lane {status}: e_y={e_y:+.3f}m  e_psi={math.degrees(e_psi):+.1f}deg',
                (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                (0, 255, 0) if valid > 0.5 else (0, 0, 255), 2,
            )
            dbg_msg = self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
            dbg_msg.header = msg.header
            self.debug_pub.publish(dbg_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectorNode()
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
