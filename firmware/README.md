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

## 2. Firmware Sketches Included
- **`firmware/esp32_amr_microros/esp32_amr_microros.ino` (Unified Main ESP32 — Recommended for Task 1):**
  Combines MPU6050 IMU (`/imu/data`, 50 Hz, `Wire` GPIO 21/22), Hiwonder encoders (`/wheel/ticks`, 25 Hz, `Wire1` GPIO 16/17), and `/cmd_vel` differential-drive motor control with 0.6 s safety watchdog and non-blocking Wi-Fi UDP micro-ROS transport.
- **`firmware/esp32_imu_microros/esp32_imu_microros.ino` (Standalone IMU Test):**
  Minimal MPU6050 micro-ROS publisher (`/imu/data` at 50 Hz) for isolated IMU & EKF verification.
- **`firmware/esp32_cam_stream/esp32_cam_stream.ino` (AI-Thinker ESP32-CAM):**
  Open in Arduino IDE (`Board: AI Thinker ESP32-CAM`), set `WIFI_SSID` / `WIFI_PASS` to your shared hotspot, upload, power from regulated `5V >= 1A` (leave `IO0` disconnected), and note the printed stream URL `http://<ESP32_CAM_IP>:81/stream`. Close any browser tabs viewing the stream before starting ROS 2 (`esp32_cam_node`).

---

## 3. Running Task 1 on Real Hardware (`run_real_task1.sh` / `bringup_real.launch.py`)

```bash
# One-command interactive runner (auto-starts micro_ros_agent + pre-flight checks):
cd ~/autonomous_project
./run_real_task1.sh

# Or launch manually:
# Terminal 1: Start micro-ROS agent for the main ESP32 (UDP port 8888)
source ~/microros_ws/install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4

# Terminal 2: Launch full ROS 2 real-hardware stack (Camera + Perception + Wheel Odom + EKF + Control)
cd ~/autonomous_project && source install/setup.bash
ros2 launch amr_bringup bringup_real.launch.py \
  cam_url:=http://<ESP32_CAM_IP>:81/stream \
  task:=1 \
  rviz:=false \
  enable_motion:=false
```
> Keep `enable_motion:=false` for sensor & lane verification; pass `enable_motion:=true target_speed:=0.25` for autonomous driving.

### ROS 2 Topics Contract (Main ESP32 `micro-ROS` <-> Laptop)
| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Laptop -> ESP32 (`BEST_EFFORT`) |
| `/wheel/ticks` | `geometry_msgs/Vector3` | ESP32 -> Laptop (`x=L_ticks, y=R_ticks, z=Bat_V`, 25 Hz) -> `wheel_odom_node` -> `/wheel/odom` + `/joint_states` |
| `/imu/data` | `sensor_msgs/Imu` | ESP32 -> Laptop (`frame_id: imu_link`, 50 Hz, `BEST_EFFORT`) |
| `/tof/range` | `sensor_msgs/Range` | ESP32 -> Laptop (`frame_id: tof_link`, Task 2) |
