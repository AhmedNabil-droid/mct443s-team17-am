"""
esp32_cam_node (Ultra-Low-Latency Real Hardware Camera Bridge for ESP32-CAM)

Supports 3 input modes via `stream_url`:
  1) `udp://<ESP32_CAM_IP>:8890`  (RECOMMENDED: zero-disconnect UDP MJPEG, ~20 FPS, ~35 ms latency!)
  2) `http://<ESP32_CAM_IP>:81/stream` (HTTP MJPEG stream fallback)
  3) `0` (USB webcam index via OpenCV)

Publishes immediately on frame arrival (zero timer latency!):
  /camera/image_raw   (sensor_msgs/Image)
  /camera/camera_info (sensor_msgs/CameraInfo)
"""
import math
import socket
import struct
import subprocess
import threading
import time
import urllib.parse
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

        self.declare_parameter('stream_url', 'udp://auto:8890')
        self.declare_parameter('width', 0)              # 0 = keep native camera size (e.g. 320x240)
        self.declare_parameter('height', 0)
        self.declare_parameter('hfov', 1.1345)          # ~65 deg standard OV2640 lens
        self.declare_parameter('frame_id', 'camera_optical_link')

        self.stream_url = str(self.get_parameter('stream_url').value).strip()
        self.req_width = int(self.get_parameter('width').value)
        self.req_height = int(self.get_parameter('height').value)
        self.hfov = float(self.get_parameter('hfov').value)
        self.frame_id = str(self.get_parameter('frame_id').value)

        self.bridge = CvBridge()
        self._stop_event = threading.Event()
        self._bridge_proc = None

        self.img_pub = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)

        self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_thread.start()

        self.get_logger().info(f'esp32_cam_node started (url={self.stream_url})')

    def _publish_frame(self, frame: np.ndarray):
        if self.req_width > 0 and self.req_height > 0:
            if frame.shape[1] != self.req_width or frame.shape[0] != self.req_height:
                frame = cv2.resize(frame, (self.req_width, self.req_height))

        h, w = frame.shape[:2]
        stamp = self.get_clock().now().to_msg()
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.frame_id

        self.img_pub.publish(img_msg)
        self.info_pub.publish(self._build_camera_info(stamp, w, h))

    def _reader_loop(self):
        if self.stream_url.isdigit():
            self._read_usb_camera(int(self.stream_url))
        elif self.stream_url.lower().startswith('tcp://'):
            self._read_tcp_wired()
        elif self.stream_url.lower().startswith('serial://'):
            self._read_serial_bridge()
        elif self.stream_url.lower().startswith('udp://'):
            self._read_udp_mjpeg()
        else:
            self._read_http_mjpeg()

    def _read_tcp_wired(self):
        """
        Receives wired USB ESP32-CAM framed JPEGs from Windows Start_Wired_Camera.bat
        over mirrored localhost TCP (default tcp://127.0.0.1:8895).
        Pure Linux socket -> zero WSL interop hang, <1 ms latency, ~15 FPS!
        """
        parsed = urllib.parse.urlparse(self.stream_url)
        host = parsed.hostname or '127.0.0.1'
        port = parsed.port or 8895

        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen(2)
        srv.settimeout(1.0)
        self.get_logger().info(
            f'Listening for wired ESP32-CAM bridge on {host}:{port} '
            '(double-click Start_Wired_Camera.bat on Desktop)...'
        )

        magic = b'\xff\xaa\x55\xcc'
        while not self._stop_event.is_set():
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            self.get_logger().info(f'Wired ESP32-CAM bridge connected from {addr}!')
            conn.settimeout(2.0)
            buf = bytearray()
            got_first = False
            try:
                while not self._stop_event.is_set():
                    try:
                        chunk = conn.recv(8192)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    buf.extend(chunk)
                    while True:
                        idx = buf.find(magic)
                        if idx == -1:
                            if len(buf) > 4:
                                del buf[:-3]
                            break
                        if idx > 0:
                            del buf[:idx]
                        if len(buf) < 8:
                            break
                        jpg_len = struct.unpack_from('<I', buf, 4)[0]
                        if jpg_len < 100 or jpg_len > 200000:
                            del buf[:4]
                            continue
                        if len(buf) < 8 + jpg_len:
                            break
                        jpg = bytes(buf[8:8 + jpg_len])
                        del buf[:8 + jpg_len]
                        if jpg[:2] == b'\xff\xd8':
                            frame = cv2.imdecode(
                                np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR
                            )
                            if frame is not None:
                                if not got_first:
                                    got_first = True
                                    self.get_logger().info(
                                        f'Receiving WIRED ESP32-CAM frames ({frame.shape[1]}x{frame.shape[0]})!'
                                    )
                                self._publish_frame(frame)
            except OSError:
                pass
            finally:
                try:
                    conn.close()
                except OSError:
                    pass
                if not self._stop_event.is_set():
                    self.get_logger().warning('Wired camera bridge disconnected, waiting...')

        try:
            srv.close()
        except OSError:
            pass

    def _read_serial_bridge(self):
        """
        Reads wired USB Serial JPEG stream (921600 baud) from ESP32-CAM plugged into Windows
        via a lightweight built-in PowerShell .NET SerialPort -> localhost TCP bridge
        (zero pip/usbipd setup, zero Wi-Fi disconnects!).
        URL formats: serial://auto  or  serial://COM8  or  serial://COM8:921600
        """
        spec = self.stream_url[len('serial://'):].strip('/')
        if ':' in spec:
            com_target, baud_str = spec.split(':', 1)
            baud = int(baud_str)
        else:
            com_target = spec or 'auto'
            baud = 921600

        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(('127.0.0.1', 0))
        tcp_port = srv.getsockname()[1]
        srv.listen(1)
        srv.settimeout(1.0)

        ps_script = f"""
$target = '{com_target}'
$baud = {baud}
$tcpPort = {tcp_port}
$buf = New-Object byte[] 8192
$tcpFails = 0
while ($true) {{
  $sp = $null; $tc = $null; $ns = $null
  try {{
    $portName = $target
    if ($portName -eq 'auto' -or [string]::IsNullOrWhiteSpace($portName)) {{
      $ports = [System.IO.Ports.SerialPort]::GetPortNames()
      if ($ports.Length -eq 0) {{ Start-Sleep -Milliseconds 700; continue }}
      $portName = $ports[$ports.Length - 1]
    }}
    try {{
      $tc = New-Object System.Net.Sockets.TcpClient '127.0.0.1', $tcpPort
      $tc.NoDelay = $true
      $ns = $tc.GetStream()
      $tcpFails = 0
    }} catch {{
      $tcpFails++
      if ($tcpFails -ge 3) {{ break }}
      Start-Sleep -Milliseconds 300
      continue
    }}
    $sp = New-Object System.IO.Ports.SerialPort $portName, $baud, 'None', 8, 'One'
    $sp.DtrEnable = $false
    $sp.RtsEnable = $false
    $sp.ReadBufferSize = 65536
    $sp.ReadTimeout = 1000
    $sp.Open()
    $bs = $sp.BaseStream
    while ($sp.IsOpen -and $tc.Connected) {{
      try {{
        $n = $bs.Read($buf, 0, $buf.Length)
        if ($n -gt 0) {{ $ns.Write($buf, 0, $n) }}
      }} catch [System.TimeoutException] {{
        continue
      }}
    }}
  }} catch {{
    Start-Sleep -Milliseconds 500
  }} finally {{
    try {{ if ($ns) {{ $ns.Close() }} }} catch {{}}
    try {{ if ($tc) {{ $tc.Close() }} }} catch {{}}
    try {{ if ($sp -and $sp.IsOpen) {{ $sp.Close() }} }} catch {{}}
  }}
}}
"""
        ps_exe = '/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe'
        self.get_logger().info(
            f'Starting wired USB Serial camera bridge ({com_target} @ {baud} -> 127.0.0.1:{tcp_port})...'
        )
        self._bridge_proc = subprocess.Popen(
            [ps_exe, '-NoProfile', '-ExecutionPolicy', 'Bypass', '-Command', ps_script],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

        magic = b'\xff\xaa\x55\xcc'
        while not self._stop_event.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            self.get_logger().info('Wired USB ESP32-CAM serial bridge connected!')
            conn.settimeout(2.0)
            buf = bytearray()
            got_first = False
            try:
                while not self._stop_event.is_set():
                    try:
                        chunk = conn.recv(8192)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    buf.extend(chunk)
                    while True:
                        idx = buf.find(magic)
                        if idx == -1:
                            if len(buf) > 4:
                                del buf[:-3]
                            break
                        if idx > 0:
                            del buf[:idx]
                        if len(buf) < 8:
                            break
                        jpg_len = struct.unpack_from('<I', buf, 4)[0]
                        if jpg_len < 100 or jpg_len > 200000:
                            del buf[:4]
                            continue
                        if len(buf) < 8 + jpg_len:
                            break
                        jpg = bytes(buf[8:8 + jpg_len])
                        del buf[:8 + jpg_len]
                        if jpg[:2] == b'\xff\xd8':
                            frame = cv2.imdecode(
                                np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR
                            )
                            if frame is not None:
                                if not got_first:
                                    got_first = True
                                    self.get_logger().info(
                                        f'Receiving WIRED ESP32-CAM frames ({frame.shape[1]}x{frame.shape[0]})!'
                                    )
                                self._publish_frame(frame)
            except OSError:
                pass
            finally:
                try:
                    conn.close()
                except OSError:
                    pass
                if not self._stop_event.is_set():
                    self.get_logger().warning('Wired camera stream interrupted, waiting to reconnect...')

        try:
            srv.close()
        except OSError:
            pass

    def _read_udp_mjpeg(self):
        parsed = urllib.parse.urlparse(self.stream_url)
        cam_host = parsed.hostname or 'auto'
        cam_port = parsed.port or 8890
        auto_mode = cam_host.lower() in ('auto', 'broadcast', '255.255.255.255')

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 524288)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.settimeout(0.25)

        def get_subnet_prefix():
            try:
                tmp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                tmp.connect(('8.8.8.8', 80))
                local_ip = tmp.getsockname()[0]
                tmp.close()
                parts = local_ip.split('.')
                if len(parts) == 4:
                    return f'{parts[0]}.{parts[1]}.{parts[2]}.', local_ip
            except OSError:
                pass
            return None, None

        def get_arp_candidates(prefix):
            """Read active LAN IPs from Linux + Windows ARP cache (fast, zero ARP flood!)."""
            ips = []
            import re, subprocess
            for cmd in (['/mnt/c/Windows/System32/arp.exe', '-a'], ['ip', 'neigh', 'show']):
                try:
                    out = subprocess.check_output(cmd, text=True, timeout=1.0, stderr=subprocess.DEVNULL)
                    for line in out.splitlines():
                        if 'INCOMPLETE' in line or 'FAILED' in line:
                            continue
                        if 'dynamic' not in line and 'REACHABLE' not in line and 'STALE' not in line and 'DELAY' not in line:
                            continue
                        for m in re.findall(r'\b(\d+\.\d+\.\d+\.\d+)\b', line):
                            if prefix and m.startswith(prefix) and not m.endswith('.255') and m not in ips:
                                ips.append(m)
                except Exception:
                    pass
            return ips

        sweep_batch_idx = [0]

        def send_discovery_sweep():
            prefix, local_ip = get_subnet_prefix()
            # 1) Always probe active ARP neighbors first (instant, zero ARP queue overflow!)
            if prefix:
                for ip in get_arp_candidates(prefix):
                    if ip == local_ip:
                        continue
                    try:
                        sock.sendto(b'SUB', (ip, cam_port))
                    except OSError:
                        pass
            # 2) Also try broadcast
            try:
                sock.sendto(b'SUB', ('255.255.255.255', cam_port))
            except OSError:
                pass
            # 3) Gently sweep 32 IPs per tick (avoids Linux ARP queue overflow!)
            if prefix:
                start_i = 1 + (sweep_batch_idx[0] * 32) % 254
                sweep_batch_idx[0] += 1
                for offset in range(32):
                    i = 1 + ((start_i - 1 + offset) % 254)
                    ip = f'{prefix}{i}'
                    if ip == local_ip:
                        continue
                    try:
                        sock.sendto(b'SUB', (ip, cam_port))
                    except OSError:
                        pass

        locked_target = None if auto_mode else (cam_host, cam_port)
        if auto_mode:
            self.get_logger().info(
                f'Auto-discovering ESP32-CAM via unicast+broadcast sweep on UDP port {cam_port}...'
            )
        else:
            self.get_logger().info(f'Subscribing to ESP32-CAM UDP stream at {cam_host}:{cam_port}...')

        last_sub = 0.0
        last_rx = 0.0
        frame_buf = {}  # fid -> (expected_chunks, {idx: bytes}, first_ts)
        got_first = False

        while not self._stop_event.is_set():
            now = time.monotonic()
            if auto_mode and locked_target is not None and (now - last_rx > 6.0):
                self.get_logger().warning('ESP32-CAM silent >6s, re-scanning subnet...')
                locked_target = None
                got_first = False

            if now - last_sub >= (1.5 if locked_target is None else 1.0):
                if locked_target is not None:
                    try:
                        sock.sendto(b'SUB', locked_target)
                    except OSError:
                        pass
                else:
                    send_discovery_sweep()
                last_sub = now

            try:
                data, sender = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.1)
                continue

            if len(data) <= 6 or data[0] != 0xAA or data[1] != 0x55:
                continue

            now = time.monotonic()
            last_rx = now
            if auto_mode and locked_target is None:
                locked_target = (sender[0], cam_port)
                self.get_logger().info(f'Auto-discovered ESP32-CAM at {sender[0]}:{cam_port}!')

            fid = data[2] | (data[3] << 8)
            idx = data[4]
            total = data[5]
            payload = data[6:]
            if total == 0 or idx >= total:
                continue

            if fid not in frame_buf:
                # Keep at most 4 in-flight frames to handle slight Wi-Fi packet reordering
                if len(frame_buf) >= 4:
                    oldest = min(frame_buf.keys(), key=lambda k: frame_buf[k][2])
                    del frame_buf[oldest]
                frame_buf[fid] = (total, {idx: payload}, now)
            else:
                frame_buf[fid][1][idx] = payload

            exp_total, cmap, _ = frame_buf[fid]
            if len(cmap) == exp_total:
                jpg = b''.join(cmap[i] for i in range(exp_total))
                # Drop this frame and any older incomplete frames
                frame_buf = {k: v for k, v in frame_buf.items() if k > fid}
                frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    if not got_first:
                        got_first = True
                        self.get_logger().info(
                            f'Connected to UDP ESP32-CAM ({frame.shape[1]}x{frame.shape[0]})!'
                        )
                    self._publish_frame(frame)

        sock.close()

    def _read_usb_camera(self, index: int):
        while not self._stop_event.is_set():
            cap = cv2.VideoCapture(index)
            if not cap.isOpened():
                self.get_logger().warning(f'Waiting for USB camera {index}...')
                time.sleep(1.5)
                continue
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.get_logger().info(f'Connected to USB camera {index}')
            while not self._stop_event.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    break
                self._publish_frame(frame)
            cap.release()
            time.sleep(0.5)

    def _read_http_mjpeg(self):
        while not self._stop_event.is_set():
            try:
                req = urllib.request.urlopen(self.stream_url, timeout=3.0)
                self.get_logger().info(f'Connected to HTTP camera stream: {self.stream_url}')
                buf = b''
                while not self._stop_event.is_set():
                    chunk = req.read(4096)
                    if not chunk:
                        break
                    buf += chunk
                    end = buf.rfind(b'\xff\xd9')
                    if end != -1:
                        start = buf.rfind(b'\xff\xd8', 0, end)
                        if start != -1:
                            jpg = buf[start:end + 2]
                            frame = cv2.imdecode(
                                np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR
                            )
                            if frame is not None:
                                self._publish_frame(frame)
                        buf = buf[end + 2:]
                    if len(buf) > 500000:
                        buf = b''
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warning(
                        f'Waiting for ESP32-CAM HTTP stream at {self.stream_url} ({exc})'
                    )
                    time.sleep(0.3)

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

    def destroy_node(self):
        self._stop_event.set()
        if self._bridge_proc is not None:
            try:
                self._bridge_proc.terminate()
                self._bridge_proc.wait(timeout=1.5)
            except Exception:
                try:
                    self._bridge_proc.kill()
                except Exception:
                    pass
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
