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
        self.declare_parameter('detection_mode', 'ipm')    # 'ipm' (sim) or 'adaptive' (real camera)
        self.declare_parameter('roi_top_ratio', 0.55)      # top of floor ROI (ignores horizon/people)
        self.declare_parameter('contrast_thresh', 22)      # floor_bg - tape_gray minimum contrast
        self.declare_parameter('max_tape_gray', 145)       # max grayscale value of black tape
        self.declare_parameter('adaptive_lookahead_m', 1.35)  # effective ground span between v_eval and v_far
        self.declare_parameter('ema_alpha', 0.40)          # low-pass smoothing on e_y & e_psi (reduces zigzag)

        self.cam_h = float(self.get_parameter('camera_height').value)
        self.cam_pitch = float(self.get_parameter('camera_pitch').value)
        self.cam_x = float(self.get_parameter('camera_x').value)
        self.default_hfov = float(self.get_parameter('default_hfov').value)
        self.lane_width = float(self.get_parameter('lane_width').value)
        self.black_thresh = int(self.get_parameter('black_threshold').value)
        self.lookahead_x = float(self.get_parameter('lookahead_x').value)
        self.publish_debug = bool(self.get_parameter('publish_debug').value)
        self.require_both_lines = bool(self.get_parameter('require_both_lines').value)
        self.detection_mode = str(self.get_parameter('detection_mode').value).strip().lower()
        self.roi_top_ratio = float(self.get_parameter('roi_top_ratio').value)
        self.contrast_thresh = int(self.get_parameter('contrast_thresh').value)
        self.max_tape_gray = int(self.get_parameter('max_tape_gray').value)
        self.adaptive_lookahead_m = max(0.30, float(self.get_parameter('adaptive_lookahead_m').value))
        self.ema_alpha = max(0.10, min(1.0, float(self.get_parameter('ema_alpha').value)))
        self._ema_initialized = False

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
        self.last_w_near = None
        self.last_w_far = None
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
            f'lane_detector_node ready (mode={self.detection_mode}, '
            f'contrast={self.contrast_thresh}, roi_top={self.roi_top_ratio:.2f}, '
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

    @staticmethod
    def _fit_weighted_segments(segs):
        """Fit line u = a * v + b weighted by Hough segment length with 1 outlier pass."""
        xs, vs, ws = [], [], []
        for x1, v1, x2, v2, length in segs:
            xs.extend([x1, x2])
            vs.extend([v1, v2])
            ws.extend([length, length])
        vs_arr = np.asarray(vs, dtype=np.float64)
        xs_arr = np.asarray(xs, dtype=np.float64)
        ws_arr = np.asarray(ws, dtype=np.float64)
        a, b = np.polyfit(vs_arr, xs_arr, 1, w=ws_arr)
        if len(vs_arr) >= 6:
            res = np.abs(xs_arr - (a * vs_arr + b))
            inliers = res <= max(18.0, 2.0 * float(np.median(res)))
            if np.sum(inliers) >= 4:
                a, b = np.polyfit(vs_arr[inliers], xs_arr[inliers], 1, w=ws_arr[inliers])
        total_len = sum(s[4] for s in segs)
        return float(a), float(b), float(total_len)

    def _process_adaptive_hough(self, frame: np.ndarray, header):
        """
        Real-hardware robust lane detector:
        1) Local horizontal contrast (bg - gray >= contrast_thresh & gray <= max_tape_gray)
           handles shiny floors, shadows, and bright ceiling lamp glare.
        2) Floor-only ROI (v >= roi_top_ratio * h) ignores people, walls, and doors.
        3) HoughLinesP + perspective sanity check + self-calibrating 40 cm width scaling
           works accurately at ANY camera pitch/height!
        """
        h, w = frame.shape[:2]
        cx = w / 2.0
        s = w / 640.0  # Resolution scale (supports both 320x240 QVGA and 640x480 VGA)
        v_start = max(0, min(h - 30, int(self.roi_top_ratio * h)))
        v_end = int(0.98 * h)

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # Unsharp mask to compensate for OV2640 lens softness
        gray = cv2.addWeighted(gray, 1.75, cv2.GaussianBlur(gray, (0, 0), 2.5), -0.75, 0)
        kw = max(15, int(round(71 * s)) | 1)
        kh = max(3, int(round(5 * s)) | 1)
        bg = cv2.blur(gray, (kw, kh))
        diff = cv2.subtract(bg, gray)
        mask = ((diff >= self.contrast_thresh) & (gray <= self.max_tape_gray)).astype(np.uint8) * 255
        mk = 2 if w <= 360 else 3
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((mk, mk), np.uint8))
        # Erase wide dark blobs (e.g. Task 2 obstacle boxes) — keep thin black tape only!
        max_tape_px = max(14, int(34 * s))
        wide_blobs = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((1, max_tape_px), np.uint8))
        mask = cv2.subtract(mask, wide_blobs)

        roi = mask[v_start:v_end, :]
        lines = cv2.HoughLinesP(
            roi, 1, np.pi / 180.0,
            threshold=max(12, int(25 * s)),
            minLineLength=max(16, int(35 * s)),
            maxLineGap=max(12, int(30 * s)),
        )

        min_dv = max(6, int(12 * s))
        left_segs, right_segs = [], []
        if lines is not None:
            for x1, y1, x2, y2 in lines[:, 0]:
                v1, v2 = y1 + v_start, y2 + v_start
                dv = v2 - v1
                du = x2 - x1
                if abs(dv) < min_dv:
                    continue
                slope = du / float(dv)  # du/dv: left leans '/' (<0), right leans '\' (>0)
                length = math.hypot(du, dv)
                u_mid = 0.5 * (x1 + x2)
                if -3.5 < slope < -0.15 and u_mid < cx + 0.15 * w:
                    left_segs.append((x1, v1, x2, v2, length))
                elif 0.15 < slope < 3.5 and u_mid > cx - 0.15 * w:
                    right_segs.append((x1, v1, x2, v2, length))

        v_eval = int(v_start + 0.72 * (v_end - v_start))
        v_far = int(v_start + 0.15 * (v_end - v_start))

        # On a 2-lane track (3 black tapes), pick ONLY the innermost tape on each side
        # of the robot so the far-outer tape of the adjacent lane never pulls the fit!
        def select_innermost_tape(segs, side: str):
            if len(segs) <= 1:
                return segs
            scored = []
            for seg in segs:
                x1, v1, x2, v2, length = seg
                slope = (x2 - x1) / float(v2 - v1)
                u_at_eval = x1 + slope * (v_eval - v1)
                scored.append((u_at_eval, seg))
            if side == 'left':
                # Innermost left boundary = largest u_at_eval still to the left of center
                cands = [item for item in scored if item[0] < cx - 0.04 * w]
                if not cands:
                    return []
                anchor_u = max(item[0] for item in cands)
            else:
                # Innermost right boundary = smallest u_at_eval still to the right of center
                cands = [item for item in scored if item[0] > cx + 0.04 * w]
                if not cands:
                    return []
                anchor_u = min(item[0] for item in cands)
            band = max(25.0, 50.0 * s)
            return [seg for u_ev, seg in cands if abs(u_ev - anchor_u) <= band]

        left_segs = select_innermost_tape(left_segs, 'left')
        right_segs = select_innermost_tape(right_segs, 'right')

        e_y, e_psi, valid = 0.0, 0.0, 0.0
        left_fit = self._fit_weighted_segments(left_segs) if left_segs else None
        right_fit = self._fit_weighted_segments(right_segs) if right_segs else None

        both_ok = False
        if left_fit is not None and right_fit is not None:
            al, bl, len_l = left_fit
            ar, br, len_r = right_fit
            ul_top, ur_top = al * v_start + bl, ar * v_start + br
            ul_bot, ur_bot = al * v_end + bl, ar * v_end + br
            w_top = ur_top - ul_top
            w_bot = ur_bot - ul_bot
            # Perspective sanity: lane must be wider at bottom than top and realistic pixel width
            if (
                len_l >= 50.0 * s and len_r >= 50.0 * s
                and w_top >= 0.12 * w and w_bot >= 0.30 * w
                and w_bot > w_top + 20.0 * s
            ):
                both_ok = True
                ul_e, ur_e = al * v_eval + bl, ar * v_eval + br
                ul_f, ur_f = al * v_far + bl, ar * v_far + br
                w_near = max(40.0 * s, ur_e - ul_e)
                w_far = max(25.0 * s, ur_f - ul_f)
                self.last_w_near = w_near
                self.last_w_far = w_far
                e_y = ((cx - 0.5 * (ul_e + ur_e)) / w_near) * self.lane_width
                ey_far = ((cx - 0.5 * (ul_f + ur_f)) / w_far) * self.lane_width
                e_psi = math.atan2(ey_far - e_y, self.adaptive_lookahead_m)
                valid = 2.0  # 2.0 = BOTH black lines locked (>0.5 keeps Task 1 & GUI identical)

        if (not both_ok) and (not self.require_both_lines) and self.last_w_near is not None:
            # Single-line fallback only if one very strong line is visible (e.g. during sharp correction)
            if left_fit is not None and left_fit[2] >= 120.0 * s:
                al, bl, _ = left_fit
                ul_e = al * v_eval + bl
                ul_f = al * v_far + bl
                u_mid_e = ul_e + 0.5 * self.last_w_near
                u_mid_f = ul_f + 0.5 * self.last_w_far
                e_y = ((cx - u_mid_e) / self.last_w_near) * self.lane_width
                ey_far = ((cx - u_mid_f) / self.last_w_far) * self.lane_width
                e_psi = math.atan2(ey_far - e_y, self.adaptive_lookahead_m)
                valid = 1.0
            elif right_fit is not None and right_fit[2] >= 120.0 * s:
                ar, br, _ = right_fit
                ur_e = ar * v_eval + br
                ur_f = ar * v_far + br
                u_mid_e = ur_e - 0.5 * self.last_w_near
                u_mid_f = ur_f - 0.5 * self.last_w_far
                e_y = ((cx - u_mid_e) / self.last_w_near) * self.lane_width
                ey_far = ((cx - u_mid_f) / self.last_w_far) * self.lane_width
                e_psi = math.atan2(ey_far - e_y, self.adaptive_lookahead_m)
                valid = 1.0

        # Smooth e_y and e_psi with an EMA low-pass filter to eliminate Hough jitter / zigzag
        if valid > 0.5:
            e_y = max(-0.20, min(0.20, e_y))
            e_psi = max(-0.60, min(0.60, e_psi))
            if self._ema_initialized:
                a = self.ema_alpha
                e_y = a * e_y + (1.0 - a) * self.last_valid_ey
                e_psi = a * e_psi + (1.0 - a) * self.last_valid_epsi
            self.last_valid_ey = e_y
            self.last_valid_epsi = e_psi
            self._ema_initialized = True
        else:
            self._ema_initialized = False

        err = Vector3()
        err.x = float(e_y)
        err.y = float(e_psi)
        err.z = float(valid)
        self.pub.publish(err)

        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
            dbg = frame.copy()
            cv2.line(dbg, (0, v_start), (w, v_start), (255, 255, 0), 1)
            cv2.line(dbg, (int(cx), v_start), (int(cx), v_end), (120, 120, 120), 1)
            if left_fit is not None:
                al, bl, _ = left_fit
                cv2.line(dbg, (int(al * v_start + bl), v_start),
                         (int(al * v_end + bl), v_end), (0, 255, 0), 3)
            if right_fit is not None:
                ar, br, _ = right_fit
                cv2.line(dbg, (int(ar * v_start + br), v_start),
                         (int(ar * v_end + br), v_end), (0, 255, 0), 3)
            if both_ok:
                al, bl, _ = left_fit
                ar, br, _ = right_fit
                cv2.line(
                    dbg,
                    (int(0.5 * (al * v_start + bl + ar * v_start + br)), v_start),
                    (int(0.5 * (al * v_end + bl + ar * v_end + br)), v_end),
                    (0, 255, 255), 2,
                )
            status = 'OK' if valid > 0.5 else 'LOST'
            font_scale = 0.45 if w <= 360 else 0.68
            thick = 1 if w <= 360 else 2
            cv2.putText(
                dbg,
                f'Lane {status}: e_y={e_y * 100:+.1f}cm  e_psi={math.degrees(e_psi):+.1f}deg',
                (10, 22 if w <= 360 else 32), cv2.FONT_HERSHEY_SIMPLEX, font_scale,
                (0, 255, 0) if valid > 0.5 else (0, 0, 255), thick,
            )
            dbg_msg = self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
            dbg_msg.header = header
            self.debug_pub.publish(dbg_msg)

    def image_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warning(f'cv_bridge conversion failed: {exc}')
            return

        if self.detection_mode == 'adaptive':
            self._process_adaptive_hough(frame, msg.header)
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
