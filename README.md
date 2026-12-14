# MCT443s Autonomous Mobile Robot (Team 17)

ROS 2 Jazzy + Gazebo Harmonic workspace for the **MCT443s: Design of Autonomous Systems** project.

## Robot Platform Summary (Final Dimensions)
- **Drive Type:** 3-Wheel Differential Drive (2 rear DC motors + 1 front ball transfer wheel)
- **Chassis Dimensions:** Rear width `200 mm` × straight sides `250 mm` + tapered front (`100 mm` @ `30°` -> `100 mm` flat nose), total length `336.6 mm`, height `55 mm`, ground clearance `54.5 mm` (`14.5 mm` above axle)
- **Rear Wheels:** Diameter `80.0 mm` (`r = 40.0 mm`), track width `244 mm` -> **total robot width `276 mm` (`<= 300 mm`)**
- **Front Ball Wheel:** `50 mm` behind the `100 mm` front flat face
- **Hardware Architecture:** ESP32 (`micro-ROS` Jazzy over Wi-Fi) + ESP32-CAM (OV2640) + External Laptop (Ubuntu 24.04 + ROS 2 Jazzy)
- **Sensors:** ESP32-CAM OV2640 (lane detection — no IR sensors), IMU, Wheel Encoders, TOF400F VL53L1X (mounted on `100 mm` front face)

## Workspace Packages
| Package | Responsibility |
|---|---|
| `amr_gazebo` | Gazebo world (`track.sdf`), robot URDF/Xacro + STL model, `ros_gz_bridge`, RViz config |
| `amr_localization` | `robot_localization` EKF fusing `/wheel/odom` + `/imu/data` -> `/odometry/filtered` |
| `amr_perception` | OpenCV lane detection (`lane_detector_node`) & ToF obstacle detection (`obstacle_detector_node`) |
| `estimation_control` | State Estimator (`estimator_node` / `estimator_node_sim`) + Stanley Motion Controller (`controller_node`) |
| `amr_bringup` | Unified launch files: `task1.launch.py`, `task2.launch.py`, `bringup_sim.launch.py`, `bringup_real.launch.py` |

## Sim-to-Real ROS 2 Topic Contract
Both Gazebo simulation and real hardware use the same ROS 2 topics (NO Gazebo ground-truth pose is used):

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `estimation_control` / Teleop | Gazebo DiffDrive / ESP32 |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | Gazebo DiffDrive / ESP32 | `amr_localization` (EKF) |
| `/imu/data` | `sensor_msgs/msg/Imu` | Gazebo IMU / ESP32 | `amr_localization` (EKF) |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `amr_localization` (EKF) | `estimation_control` |
| `/estimated_state` | `geometry_msgs/msg/Twist` | `estimation_control` | `estimation_control` (controller) |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo Camera / ESP32-CAM | `amr_perception` |
| `/camera/lane_debug` | `sensor_msgs/msg/Image` | `amr_perception` | RViz / `rqt_image_view` |
| `/lane_offset` | `std_msgs/msg/Float32` | `amr_perception` | `estimation_control` (controller) |
| `/tof/range` | `sensor_msgs/msg/Range` | Gazebo Bridge / ESP32 (VL53L1X) | `amr_perception` |
| `/obstacle/detected` | `std_msgs/msg/Bool` | `amr_perception` | `estimation_control` (controller) |

## Build & Run (Simulation)
```bash
cd ~/autonomous_project
colcon build --symlink-install
source install/setup.bash

# Task 1 (Single lane following)
ros2 launch amr_bringup task1.launch.py

# Task 2 (Two lanes + obstacle avoidance)
ros2 launch amr_bringup task2.launch.py

# Enable autonomous controller motion (once Perception OpenCV is ready):
ros2 launch amr_bringup task1.launch.py enable_motion:=true
ros2 launch amr_bringup task2.launch.py enable_motion:=true

# Manual keyboard test (second terminal, English keyboard)
source ~/autonomous_project/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Optional arguments: `rviz:=false`, `headless:=true`.
