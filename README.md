# MCT443s Autonomous Mobile Robot (Team 17)

ROS 2 Jazzy + Gazebo Harmonic workspace for the **MCT443s: Design of Autonomous Systems** project.

## Robot Platform Summary (Final CAD Dimensions)
- **Drive Type:** 3-Wheel Differential Drive (2 rear DC motors + 1 front ball transfer wheel)
- **Chassis Dimensions:** Rear width `170 mm` × straight sides `150 mm` + tapered front (`100 mm` @ `30°` -> `70 mm` flat nose), total length `236.6 mm`, height `55 mm`, ground clearance `55.75 mm` (`14.5 mm` above axle)
- **Rear Wheels:** Diameter `82.5 mm` (`r = 41.25 mm`), track width `222 mm` -> **total robot width `254 mm` (`<= 300 mm`)**
- **Front Ball Wheel:** `50 mm` behind the `70 mm` front flat face
- **Center of Gravity (CAD):** `87.119 mm` from rear face, `85.003 mm` from side (centered)
- **Hardware Architecture:** ESP32 (`micro-ROS` Jazzy over Wi-Fi) + ESP32-CAM (OV2640) + External Laptop (Ubuntu 24.04 + ROS 2 Jazzy)
- **Sensors:** ESP32-CAM OV2640 (lane detection — no IR sensors), IMU, Wheel Encoders, TOF400F VL53L1X (mounted on `70 mm` front face)

## Workspace Packages
| Package | Responsibility |
|---|---|
| `amr_gazebo` | Gazebo world (`track.sdf`), robot URDF/Xacro model, `ros_gz_bridge` config, simulation launch files |
| `amr_perception` | OpenCV lane detection & ToF obstacle detection |
| `amr_localization` | `robot_localization` EKF fusing wheel odometry + IMU |
| `amr_control` | Lateral/longitudinal control (PID/Stanley) + Task 2 lane-switching state machine |
| `amr_bringup` | Top-level launch files (Simulation & Real Hardware) |

## Sim-to-Real ROS 2 Topic Contract
Both Gazebo simulation and real hardware (ESP32 + phone camera) use the exact same topics:

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `amr_control` / Teleop | Gazebo DiffDrive / ESP32 |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | Gazebo DiffDrive / ESP32 | `amr_localization` (EKF) |
| `/imu/data` | `sensor_msgs/msg/Imu` | Gazebo IMU / ESP32 | `amr_localization`, `amr_control` |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo Camera / ESP32-CAM | `amr_perception` |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo Camera | `amr_perception` |
| `/tof/range` | `sensor_msgs/msg/Range` | Gazebo Bridge / ESP32 (VL53L1X) | `amr_perception`, `amr_control` |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `amr_localization` (EKF) | `amr_control` |
| `/lane/error` | `geometry_msgs/msg/Vector3` | `amr_perception` | `amr_control` |
| `/obstacle/detected` | `std_msgs/msg/Bool` | `amr_perception` | `amr_control` |

Simulation-only helper topics: `/clock`, `/tf`, `/joint_states`, `/tof/scan` (raw ToF rays, converted to `/tof/range` by `tof_scan_to_range.py`).

## TF Tree
```text
odom -> base_footprint -> base_link
                            |-- left_wheel_link
                            |-- right_wheel_link
                            |-- caster_wheel_link
                            |-- camera_link -> camera_optical_link
                            |-- imu_link
                            |-- camera_mast_link
                            +-- tof_link
```

## Build & Run (Simulation)
```bash
cd ~/autonomous_project
colcon build --symlink-install
source install/setup.bash

# Task 1 (single lane)
ros2 launch amr_gazebo sim_task1.launch.py

# Task 2 (two lanes + obstacles)
ros2 launch amr_gazebo sim_task2.launch.py

# Drive manually (second terminal)
source ~/autonomous_project/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Optional launch arguments: `rviz:=false`, `headless:=true` (Gazebo without GUI).
