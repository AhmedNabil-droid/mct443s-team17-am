# Team 17 Hardware Firmware & Integration Guide

This folder contains the verified ESP32 firmware and hardware pinout for the physical AMR (MCT443s — Team 17), so any teammate can continue hardware integration directly with the ROS 2 workspace (`amr_bringup/launch/bringup_real.launch.py`).

---

## 1. Verified Wiring & I2C Bus Allocation (Main ESP32)

The ESP32 uses **two separate hardware I2C buses** so the motor driver never interferes with the IMU or ToF sensor:

| Device | I2C Bus | ESP32 Pins | I2C Address | Notes |
|---|---|---|---|---|
| **Hiwonder 4-Ch Motor Driver** | `Wire1` (Bus 2) | `SDA -> GPIO 16`, `SCL -> GPIO 17`, `GND -> GND` | `0x34` | Power from 12V battery (`Power Port +/-`). Do **not** connect IIC `5V` to ESP32 `3V3`. |
| **IMU** | `Wire` (Bus 1) | `SDA -> GPIO 21`, `SCL -> GPIO 22`, `GND -> GND` | `0x68` / `0x28` | Shared I2C bus with ToF (different addresses). |
| **ToF (`VL53L1X`)** | `Wire` (Bus 1) | `SDA -> GPIO 21`, `SCL -> GPIO 22`, `GND -> GND` | `0x29` | Shared I2C bus with IMU. |

### Motor & Wheel Mapping (`GA25-370 DC 12V`)
- **Left Wheel:** Channel **`M2`** (`LEFT_SIGN = -1` for forward)
- **Right Wheel:** Channel **`M4`** (`RIGHT_SIGN = +1` for forward)
- **Hiwonder Config:** `MOTOR_TYPE_ADDR (20) = 3` (`MOTOR_TYPE_JGB`), `MOTOR_ENCODER_POLARITY_ADDR (21) = 0`
- **Speed Control Register:** `MOTOR_FIXED_SPEED_ADDR (51)` — verified closed-loop speed control (`int8_t[4]`, range `[-50, 50]`).
- **Battery Voltage Register:** `ADC_BAT_ADDR (0)` (`uint16_t` millivolts).
- **Encoder Totals Register:** `MOTOR_ENCODER_TOTAL_ADDR (60)` (`int32_t[4]`).

---

## 2. ESP32-CAM (`esp32_cam_stream/esp32_cam_stream.ino`)
1. Open `firmware/esp32_cam_stream/esp32_cam_stream.ino` in Arduino IDE (`Board: AI Thinker ESP32-CAM`).
2. Set `WIFI_SSID` and `WIFI_PASS` to your shared Hotspot/Router credentials and upload.
3. Power from **5V + GND** (regulated 5V >= 1A, e.g. Buck Converter; leave `IO0` unconnected).
4. Note the printed stream URL: `http://<ESP32_CAM_IP>:81/stream`.

---

## 3. Running with ROS 2 (`bringup_real.launch.py`)

```bash
# Terminal 1: Start micro-ROS agent for the main ESP32 (UDP port 8888)
source ~/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

# Terminal 2: Launch full ROS 2 real-hardware stack (Camera + Perception + EKF + Control + RViz)
cd ~/autonomous_project && source install/setup.bash
ros2 launch amr_bringup bringup_real.launch.py \
  cam_url:=http://<ESP32_CAM_IP>:81/stream \
  task:=1 \
  enable_motion:=false
```
> Keep `enable_motion:=false` for sensor verification; pass `enable_motion:=true target_speed:=0.30` for autonomous driving.

### ROS 2 Topics Expected from Main ESP32 (`micro-ROS`)
| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Laptop -> ESP32 |
| `/wheel/odom` | `nav_msgs/Odometry` | ESP32 -> Laptop (`frame_id: odom`, `child_frame_id: base_footprint`) |
| `/imu/data` | `sensor_msgs/Imu` | ESP32 -> Laptop (`frame_id: imu_link`) |
| `/tof/range` | `sensor_msgs/Range` | ESP32 -> Laptop (`frame_id: tof_link`) |
