"""
task1_gui_node (Team 17 AMR — Task 1 Wireless Control Window & Live Dashboard)

Provides a lightweight Tkinter control panel with:
  - START TASK 1 button  -> publishes /control/enable (True)
  - EMERGENCY STOP button (and Space / Esc keys) -> publishes /control/enable (False) + zero /cmd_vel
  - Live Cruise Speed slider -> publishes /control/target_speed
  - Live ESP32-CAM + OpenCV Lane Detection feed (/lane/debug_image)
  - Live IMU, Wheel Encoders, Battery Voltage, EKF Distance (0..10 m), and Lane Centering meter
"""
import math
import threading
import time
import tkinter as tk
from tkinter import ttk

import cv2
from cv_bridge import CvBridge
from PIL import Image as PILImage
from PIL import ImageTk
import rclpy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, Range
from std_msgs.msg import Bool, Float32, String


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class Task1GuiRosNode(Node):

    def __init__(self):
        super().__init__('task1_gui_node')
        self.declare_parameter('task', 1)
        self.declare_parameter('target_speed', 0.25)
        self.declare_parameter('track_length', 0.0)

        self.task = int(self.get_parameter('task').value)
        self.default_speed = float(self.get_parameter('target_speed').value)
        self.track_length = float(self.get_parameter('track_length').value)  # <=0 means unlimited

        self.bridge = CvBridge()
        self.lock = threading.Lock()

        # Shared telemetry state
        self.latest_rgb = None
        self.cam_last_ts = 0.0
        self.cam_fps = 0.0
        self._cam_times = []

        self.imu_last_ts = 0.0
        self.imu_yaw_deg = 0.0
        self.imu_wz = 0.0

        self.ticks_last_ts = 0.0
        self.ticks_l = 0.0
        self.ticks_r = 0.0
        self.battery_v = 0.0

        self.tof_last_ts = 0.0
        self.tof_range_m = 4.0
        self.obstacle_detected = False

        self.lane_ey = 0.0
        self.lane_epsi_deg = 0.0
        self.lane_valid = False
        self.lane_last_ts = 0.0

        self.cmd_v = 0.0
        self.cmd_w = 0.0

        self.status_str = 'IDLE'
        self.dist_m = 0.0
        self.ekf_vx = 0.0

        # Publishers
        self.enable_pub = self.create_publisher(Bool, '/control/enable', 10)
        self.speed_pub = self.create_publisher(Float32, '/control/target_speed', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Subscriptions
        self.create_subscription(Image, '/lane/debug_image', self.debug_img_cb, 5)
        self.create_subscription(Vector3, '/lane/error', self.lane_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Vector3, '/wheel/ticks', self.ticks_cb, qos_profile_sensor_data)
        self.create_subscription(Range, '/tof/range', self.tof_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, '/obstacle/detected', self.obs_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.ekf_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.create_subscription(String, '/control/status', self.status_cb, 10)

    def debug_img_cb(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            now = time.monotonic()
            with self.lock:
                self.latest_rgb = rgb
                self.cam_last_ts = now
                self._cam_times.append(now)
                self._cam_times = [t for t in self._cam_times if now - t <= 2.0]
                if len(self._cam_times) >= 2:
                    span = self._cam_times[-1] - self._cam_times[0]
                    self.cam_fps = (len(self._cam_times) - 1) / span if span > 0 else 0.0
        except Exception:
            pass

    def lane_cb(self, msg: Vector3):
        with self.lock:
            self.lane_ey = float(msg.x)
            self.lane_epsi_deg = math.degrees(float(msg.y))
            self.lane_valid = float(msg.z) > 0.5
            self.lane_last_ts = time.monotonic()

    def imu_cb(self, msg: Imu):
        with self.lock:
            self.imu_yaw_deg = math.degrees(yaw_from_quaternion(msg.orientation))
            self.imu_wz = float(msg.angular_velocity.z)
            self.imu_last_ts = time.monotonic()

    def ticks_cb(self, msg: Vector3):
        with self.lock:
            self.ticks_l = float(msg.x)
            self.ticks_r = float(msg.y)
            self.battery_v = float(msg.z)
            self.ticks_last_ts = time.monotonic()

    def tof_cb(self, msg: Range):
        with self.lock:
            self.tof_range_m = float(msg.range)
            self.tof_last_ts = time.monotonic()

    def obs_cb(self, msg: Bool):
        with self.lock:
            self.obstacle_detected = bool(msg.data)

    def ekf_cb(self, msg: Odometry):
        with self.lock:
            self.ekf_vx = float(msg.twist.twist.linear.x)

    def cmd_cb(self, msg: Twist):
        with self.lock:
            self.cmd_v = float(msg.linear.x)
            self.cmd_w = float(msg.angular.z)

    def status_cb(self, msg: String):
        parts = msg.data.split('|')
        with self.lock:
            self.status_str = parts[0]
            if len(parts) >= 2 and '/' in parts[1]:
                try:
                    d_str, t_str = parts[1].split('/')
                    self.dist_m = float(d_str)
                    self.track_length = float(t_str)
                except ValueError:
                    pass

    def send_start(self, speed_mps: float):
        sp = Float32()
        sp.data = float(speed_mps)
        self.speed_pub.publish(sp)

        en = Bool()
        en.data = True
        self.enable_pub.publish(en)

    def send_stop(self):
        en = Bool()
        en.data = False
        self.enable_pub.publish(en)

        # Immediately send zero velocity packets directly to ESP32 for instant halt
        zero = Twist()
        for _ in range(4):
            self.cmd_pub.publish(zero)

    def send_speed(self, speed_mps: float):
        sp = Float32()
        sp.data = float(speed_mps)
        self.speed_pub.publish(sp)


class Task1DashboardApp:

    BG = '#0f172a'
    CARD = '#1e293b'
    FG = '#f8fafc'
    MUTED = '#94a3b8'
    GREEN = '#16a34a'
    RED = '#dc2626'
    AMBER = '#f59e0b'
    BLUE = '#2563eb'

    def __init__(self, ros_node: Task1GuiRosNode):
        self.node = ros_node
        self.root = tk.Tk()
        task_label = 'Task 1 (Lane Following)' if self.node.task == 1 else 'Task 2 (Obstacle Avoidance)'
        self.root.title(f'Team 17 AMR — {task_label} Control Panel')
        self.root.configure(bg=self.BG)
        self.root.geometry('1040x620')
        self.root.minsize(920, 540)

        self._tk_img = None
        self.speed_var = tk.DoubleVar(value=round(self.node.default_speed, 2))

        self._build_ui()

        # Panic stop shortcuts (Space or Escape)
        self.root.bind('<space>', lambda e: self._on_stop())
        self.root.bind('<Escape>', lambda e: self._on_stop())
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

        self.root.after(60, self._refresh)

    def _build_ui(self):
        # -------- Top Action Bar (START / STOP / Speed) --------
        top = tk.Frame(self.root, bg=self.CARD, padx=14, pady=12)
        top.pack(fill=tk.X, padx=10, pady=(10, 6))

        self.btn_start = tk.Button(
            top, text=f'▶  START TASK {self.node.task}', command=self._on_start,
            bg=self.GREEN, fg='white', activebackground='#15803d', activeforeground='white',
            font=('Segoe UI', 14, 'bold'), relief=tk.FLAT, padx=24, pady=10, cursor='hand2',
        )
        self.btn_start.pack(side=tk.LEFT, padx=(0, 12))

        self.btn_stop = tk.Button(
            top, text='■  STOP (Space)', command=self._on_stop,
            bg=self.RED, fg='white', activebackground='#b91c1c', activeforeground='white',
            font=('Segoe UI', 14, 'bold'), relief=tk.FLAT, padx=24, pady=10, cursor='hand2',
        )
        self.btn_stop.pack(side=tk.LEFT, padx=(0, 20))

        spd_frame = tk.Frame(top, bg=self.CARD)
        spd_frame.pack(side=tk.LEFT, padx=8)
        tk.Label(spd_frame, text='Cruise Speed (m/s)', bg=self.CARD, fg=self.MUTED,
                 font=('Segoe UI', 9, 'bold')).pack(anchor='w')
        spd_row = tk.Frame(spd_frame, bg=self.CARD)
        spd_row.pack()
        self.spd_scale = tk.Scale(
            spd_row, from_=0.15, to=0.55, resolution=0.05, orient=tk.HORIZONTAL,
            variable=self.speed_var, command=self._on_speed_change,
            bg=self.CARD, fg=self.FG, troughcolor='#334155', highlightthickness=0,
            length=170, showvalue=False,
        )
        self.spd_scale.pack(side=tk.LEFT)
        self.lbl_speed = tk.Label(
            spd_row, text=f'{self.speed_var.get():.2f} m/s', bg=self.CARD, fg=self.FG,
            font=('Consolas', 11, 'bold'), width=9,
        )
        self.lbl_speed.pack(side=tk.LEFT, padx=(6, 0))

        self.lbl_status_badge = tk.Label(
            top, text='  IDLE  ', bg='#334155', fg='white',
            font=('Segoe UI', 12, 'bold'), padx=14, pady=8,
        )
        self.lbl_status_badge.pack(side=tk.RIGHT)

        # -------- Main Split: Camera Left | Telemetry Right --------
        main = tk.Frame(self.root, bg=self.BG)
        main.pack(fill=tk.BOTH, expand=True, padx=10, pady=(4, 10))

        # Left: Camera Feed Card
        cam_card = tk.Frame(main, bg=self.CARD, padx=10, pady=10)
        cam_card.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

        cam_hdr = tk.Frame(cam_card, bg=self.CARD)
        cam_hdr.pack(fill=tk.X, pady=(0, 6))
        tk.Label(cam_hdr, text='ESP32-CAM Live Lane Detection (/lane/debug_image)',
                 bg=self.CARD, fg=self.FG, font=('Segoe UI', 11, 'bold')).pack(side=tk.LEFT)
        self.lbl_cam_fps = tk.Label(cam_hdr, text='0.0 FPS', bg=self.CARD, fg=self.MUTED,
                                    font=('Consolas', 10, 'bold'))
        self.lbl_cam_fps.pack(side=tk.RIGHT)

        self.cam_canvas = tk.Label(
            cam_card, bg='#020617', fg=self.MUTED,
            text='Waiting for Wired ESP32-CAM...\nDouble-click Start_Wired_Camera.bat on Windows Desktop',
            font=('Segoe UI', 11),
        )
        self.cam_canvas.pack(fill=tk.BOTH, expand=True)

        # Right: Telemetry Card
        right = tk.Frame(main, bg=self.BG, width=360)
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        # 1) Distance Progress Card
        dist_card = tk.Frame(right, bg=self.CARD, padx=12, pady=10)
        dist_card.pack(fill=tk.X, pady=(0, 8))
        tk.Label(dist_card, text='Distance Traveled (Auto-Stop When Black Lines End)',
                 bg=self.CARD, fg=self.MUTED, font=('Segoe UI', 9, 'bold')).pack(anchor='w')
        self.lbl_dist = tk.Label(dist_card, text='0.00 m (Line-End Stop)',
                                 bg=self.CARD, fg=self.FG, font=('Consolas', 14, 'bold'))
        self.lbl_dist.pack(anchor='w', pady=(2, 6))
        self.progress = ttk.Progressbar(dist_card, orient=tk.HORIZONTAL, mode='determinate', maximum=100)
        self.progress.pack(fill=tk.X)

        # 2) Lane Centering Meter Card
        lane_card = tk.Frame(right, bg=self.CARD, padx=12, pady=10)
        lane_card.pack(fill=tk.X, pady=(0, 8))
        tk.Label(lane_card, text='Lane Centering (40 cm Width — No Tape Touch!)',
                 bg=self.CARD, fg=self.MUTED, font=('Segoe UI', 9, 'bold')).pack(anchor='w')
        self.lbl_lane = tk.Label(lane_card, text='NO LANE DETECTED',
                                 bg=self.CARD, fg=self.AMBER, font=('Consolas', 12, 'bold'))
        self.lbl_lane.pack(anchor='w', pady=(2, 6))
        self.lane_meter = tk.Canvas(lane_card, height=44, bg='#020617', highlightthickness=0)
        self.lane_meter.pack(fill=tk.X)

        # 3) Wireless Sensor Health Card
        sens_card = tk.Frame(right, bg=self.CARD, padx=12, pady=10)
        sens_card.pack(fill=tk.BOTH, expand=True)
        tk.Label(sens_card, text='Live Wireless Telemetry',
                 bg=self.CARD, fg=self.MUTED, font=('Segoe UI', 9, 'bold')).pack(anchor='w', pady=(0, 6))

        self.lbl_imu = self._make_sensor_row(sens_card, 'MPU6050 IMU:')
        self.lbl_bat = self._make_sensor_row(sens_card, 'Battery & Ticks:')
        self.lbl_tof = self._make_sensor_row(sens_card, 'ToF Obstacle Sensor:')
        self.lbl_cam = self._make_sensor_row(sens_card, 'ESP32-CAM (Wired):')
        self.lbl_cmd = self._make_sensor_row(sens_card, 'Motor /cmd_vel:')

        tk.Label(
            sens_card,
            text='Safety: Car stops automatically if black lane\nlines disappear or when 10 m is reached.',
            bg=self.CARD, fg=self.MUTED, font=('Segoe UI', 9), justify=tk.LEFT,
        ).pack(anchor='w', side=tk.BOTTOM, pady=(10, 0))

    def _make_sensor_row(self, parent, title: str):
        row = tk.Frame(parent, bg=self.CARD)
        row.pack(fill=tk.X, pady=4)
        tk.Label(row, text=title, bg=self.CARD, fg=self.MUTED,
                 font=('Segoe UI', 9, 'bold')).pack(anchor='w')
        val = tk.Label(row, text='Waiting...', bg=self.CARD, fg=self.FG,
                       font=('Consolas', 10))
        val.pack(anchor='w')
        return val

    def _on_start(self):
        self.node.send_start(self.speed_var.get())

    def _on_stop(self):
        self.node.send_stop()

    def _on_speed_change(self, _val):
        spd = float(self.speed_var.get())
        self.lbl_speed.config(text=f'{spd:.2f} m/s')
        self.node.send_speed(spd)

    def _on_close(self):
        self.node.send_stop()
        time.sleep(0.05)
        self.root.destroy()

    def _draw_lane_meter(self, e_y: float, valid: bool):
        c = self.lane_meter
        c.delete('all')
        w = max(200, c.winfo_width())
        h = 44
        # Draw left & right black tape walls
        c.create_rectangle(6, 4, 16, h - 4, fill='#ffffff', outline='')
        c.create_rectangle(w - 16, 4, w - 6, h - 4, fill='#ffffff', outline='')
        # Center dashed line
        c.create_line(w / 2, 4, w / 2, h - 4, fill='#475569', dash=(4, 4))
        if valid:
            # e_y > 0 means lane center is to the LEFT -> car is shifted RIGHT
            norm = max(-1.0, min(1.0, -e_y / 0.12))
            cx = (w / 2) + norm * ((w / 2) - 26)
            color = self.GREEN if abs(e_y) < 0.035 else (self.AMBER if abs(e_y) < 0.055 else self.RED)
            c.create_rectangle(cx - 12, 10, cx + 12, h - 10, fill=color, outline='white', width=2)
        else:
            c.create_text(w / 2, h / 2, text='NO TRACK LINES', fill=self.RED, font=('Consolas', 10, 'bold'))

    def _refresh(self):
        now = time.monotonic()
        with self.node.lock:
            rgb = self.node.latest_rgb
            cam_age = now - self.node.cam_last_ts if self.node.cam_last_ts > 0 else 99.0
            cam_fps = self.node.cam_fps
            imu_age = now - self.node.imu_last_ts if self.node.imu_last_ts > 0 else 99.0
            imu_yaw = self.node.imu_yaw_deg
            imu_wz = self.node.imu_wz
            ticks_age = now - self.node.ticks_last_ts if self.node.ticks_last_ts > 0 else 99.0
            ticks_l = self.node.ticks_l
            ticks_r = self.node.ticks_r
            bat_v = self.node.battery_v
            tof_age = now - self.node.tof_last_ts if self.node.tof_last_ts > 0 else 99.0
            tof_m = self.node.tof_range_m
            obs_det = self.node.obstacle_detected
            lane_ey = self.node.lane_ey
            lane_epsi = self.node.lane_epsi_deg
            lane_valid = self.node.lane_valid and (now - self.node.lane_last_ts < 1.0)
            cmd_v = self.node.cmd_v
            cmd_w = self.node.cmd_w
            status = self.node.status_str
            dist_m = self.node.dist_m
            track_len = self.node.track_length

        # Status badge
        badge_bg = '#334155'
        if 'RUNNING' in status or 'SWITCH' in status:
            badge_bg = self.GREEN if 'RUNNING' in status else self.BLUE
        elif 'NO LANE' in status or 'FLICKER' in status:
            badge_bg = self.AMBER
        elif 'STOPPED' in status:
            badge_bg = self.RED
        elif 'FINISHED' in status:
            badge_bg = self.BLUE
        self.lbl_status_badge.config(text=f'  {status}  ', bg=badge_bg)

        # Distance progress
        if track_len > 0.0:
            self.lbl_dist.config(text=f'{dist_m:.2f} m / {track_len:.2f} m')
            self.progress['value'] = min(100.0, max(0.0, (dist_m / track_len) * 100.0))
        else:
            self.lbl_dist.config(text=f'{dist_m:.2f} m (Stops when lines end)')
            self.progress['value'] = min(100.0, max(0.0, (dist_m / 10.0) * 100.0))

        # Lane centering
        if lane_valid:
            col = self.GREEN if abs(lane_ey) < 0.035 else (self.AMBER if abs(lane_ey) < 0.055 else self.RED)
            self.lbl_lane.config(
                text=f'LANE OK | e_y={lane_ey * 100:+.1f} cm  e_psi={lane_epsi:+.1f}°',
                fg=col,
            )
        else:
            self.lbl_lane.config(text='NO LANE DETECTED -> AUTO STOP', fg=self.RED)
        self._draw_lane_meter(lane_ey, lane_valid)

        # Sensor rows
        if imu_age < 1.0:
            self.lbl_imu.config(text=f'OK | Yaw={imu_yaw:+.1f}°  wz={imu_wz:+.3f} rad/s', fg='#4ade80')
        else:
            self.lbl_imu.config(text='OFFLINE (Check ESP32 + micro-ROS)', fg='#f87171')

        if ticks_age < 1.0:
            bat_col = '#4ade80' if bat_v >= 10.8 else '#f87171'
            self.lbl_bat.config(text=f'OK | {bat_v:.2f} V | L={ticks_l:.0f} R={ticks_r:.0f}', fg=bat_col)
        else:
            self.lbl_bat.config(text='OFFLINE (Check 12V Battery / Wire1)', fg='#f87171')

        if tof_age < 1.5:
            if obs_det:
                self.lbl_tof.config(text=f'OBSTACLE! {tof_m:.2f} m ({tof_m * 100:.0f} cm)', fg='#f87171')
            else:
                self.lbl_tof.config(text=f'CLEAR | {tof_m:.2f} m ({tof_m * 100:.0f} cm)', fg='#4ade80')
        else:
            self.lbl_tof.config(text='OFFLINE (Check ToF SDA=21 SCL=22)', fg='#f87171')

        if cam_age < 2.0:
            self.lbl_cam.config(text=f'OK | {cam_fps:.1f} FPS', fg='#4ade80')
            self.lbl_cam_fps.config(text=f'{cam_fps:.1f} FPS', fg='#4ade80')
        else:
            self.lbl_cam.config(text='OFFLINE (Plug USB / close Serial Monitor)', fg='#f87171')
            self.lbl_cam_fps.config(text='0.0 FPS', fg='#f87171')

        self.lbl_cmd.config(text=f'v={cmd_v:+.2f} m/s  |  w={cmd_w:+.2f} rad/s', fg=self.FG)

        # Camera image
        if rgb is not None and cam_age < 2.0:
            cw = max(320, self.cam_canvas.winfo_width() - 4)
            ch = max(240, self.cam_canvas.winfo_height() - 4)
            h, w = rgb.shape[:2]
            scale = min(cw / w, ch / h)
            nw, nh = max(1, int(w * scale)), max(1, int(h * scale))
            resized = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_AREA)
            pil_img = PILImage.fromarray(resized)
            self._tk_img = ImageTk.PhotoImage(image=pil_img)
            self.cam_canvas.config(image=self._tk_img, text='')

        self.root.after(60, self._refresh)

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    ros_node = Task1GuiRosNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    spin_thread.start()

    try:
        app = Task1DashboardApp(ros_node)
        app.run()
    except KeyboardInterrupt:
        ros_node.send_stop()
    finally:
        ros_node.send_stop()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
