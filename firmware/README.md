# Team 17 Hardware Firmware & Integration Guide

This folder contains the ESP32 firmware for the physical AMR (MCT443s — Team 17), ready to run directly with `amr_bringup/launch/bringup_real.launch.py` and `./run_real.sh`.

---

## 1. Verified Wiring & Bus Allocation (Main ESP32)

The ESP32 uses **two separate I2C buses + Hardware UART2** so the motor driver, IMU, and TOF400F laser sensor never interfere with each other:

| Device | Bus | ESP32 Pins | Address / Baud | Notes |
|---|---|---|---|---|
| **Hiwonder 4-Ch Motor Driver** | `Wire1` (I2C 2) | `SDA -> GPIO 16`, `SCL -> GPIO 17`, `GND -> GND` | `0x34` | Power from 12V battery (`Power Port +/-`). Do **not** connect IIC `5V` to ESP32 `3V3`. |
| **MPU6050 IMU** | `Wire` (I2C 1) | `SDA -> GPIO 21`, `SCL -> GPIO 22`, `GND -> GND` | `0x68` | Powered from `3V3` (or `5V` if board has LDO). Calibrated automatically at boot (keep robot still ~1 s). |
| **TOF400F (`VL53L1` module)** | `Serial2` (UART2) | `TXD (Green) -> GPIO 18 (RX2)`, `RXD (White) -> GPIO 19 (TX2)`, `VIN (Red) -> 3V3/5V`, `GND (Black) -> GND` | `115200` (Modbus-RTU) | Uses TOF400F factory default UART Modbus mode (`25 Hz` non-blocking polling). Leave `SDA`/`SCL` pins on TOF400F unconnected! |

### Motor & Wheel Mapping (`GA25-370 DC 12V`)
- **Left Wheel:** Channel **`M2`** (`LEFT_SIGN = -1` for forward)
- **Right Wheel:** Channel **`M4`** (`RIGHT_SIGN = +1` for forward)
- **Hiwonder Config:** `MOTOR_TYPE_ADDR (20) = 3` (`MOTOR_TYPE_JGB`), `MOTOR_ENCODER_POLARITY_ADDR (21) = 0`
- **Speed Control Register:** `MOTOR_FIXED_SPEED_ADDR (51)` — closed-loop speed control (`int8_t[4]`, range `[-50, 50]`).
- **Battery Voltage Register:** `ADC_BAT_ADDR (0)` (`uint16_t` millivolts).
- **Encoder Totals Register:** `MOTOR_ENCODER_TOTAL_ADDR (60)` (`int32_t[4]`).

---

## 2. Flashing Firmware (`arduino-cli`)

1. Edit `WIFI_SSID` and `WIFI_PASS` (must be **2.4 GHz** hotspot) in:
   - `firmware/esp32_motor_driver/esp32_motor_driver.ino`
   - `firmware/esp32_cam_stream/esp32_cam_stream.ino`
2. Compile & upload using `./flash_esp32.sh`:
   ```bash
   ./flash_esp32.sh 1 /dev/ttyUSB0   # Main ESP32 (Hiwonder + Encoders + MPU6050 + TOF400F)
   ./flash_esp32.sh 2 /dev/ttyUSB0   # ESP32-CAM (connect IO0 -> GND while flashing)
   ```
3. Note the ESP32-CAM stream URL printed on Serial Monitor (`115200` baud): `http://<ESP32_CAM_IP>:81/stream`.

---

## 3. Running Task 1 & Task 2 on Real Hardware

```bash
cd ~/Downloads/mct443s-team17-am-main
./run_real.sh
```
Menu options:
- **`[1]`** Task 1 (Single Lane — Camera + MPU6050 + Encoders)
- **`[2]`** Task 2 (Two Lanes + Obstacle Avoidance — Camera + MPU6050 + Encoders + TOF400F)
- **`[3]`** Sensors & RViz Digital Twin Check (`enable_motion:=false`)

### ROS 2 Topics Bridged from Main ESP32 (`esp32_base_node`)
| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Laptop -> ESP32 |
| `/wheel/odom` | `nav_msgs/Odometry` | ESP32 -> Laptop (`odom` -> `base_footprint`) |
| `/imu/data` | `sensor_msgs/Imu` | ESP32 -> Laptop (`imu_link`, MPU6050) |
| `/tof/range` | `sensor_msgs/Range` | ESP32 -> Laptop (`tof_link`, TOF400F) |
| `/joint_states` | `sensor_msgs/JointState` | ESP32 -> Laptop (wheel angles for RViz) |
