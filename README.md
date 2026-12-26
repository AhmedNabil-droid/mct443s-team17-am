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
| `amr_perception` | OpenCV IPM lane detection (`lane_detector_node` + `/lane/debug_image`) & ToF obstacle detection (`obstacle_detector_node`) |
| `amr_control` | Stanley + IMU-damped lane keeping & Task 2 S-curve obstacle-avoidance state machine |
| `amr_bringup` | Unified launch files: `task1.launch.py`, `task2.launch.py`, `bringup_sim.launch.py`, `bringup_real.launch.py` |

## Sim-to-Real ROS 2 Topic Contract
Both Gazebo simulation and real hardware use the same ROS 2 topics (NO Gazebo ground-truth pose is used):

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `amr_control` / Teleop | Gazebo DiffDrive / ESP32 |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | Gazebo DiffDrive / ESP32 | `amr_localization` (EKF) |
| `/imu/data` | `sensor_msgs/msg/Imu` | Gazebo IMU / ESP32 | `amr_localization` (EKF), `amr_control` |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `amr_localization` (EKF) | `amr_control` |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo Camera / ESP32-CAM | `amr_perception` |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo Camera | `amr_perception` |
| `/lane/debug_image` | `sensor_msgs/msg/Image` | `amr_perception` | RViz (`Lane Debug Camera`) / `rqt_image_view` |
| `/lane/error` | `geometry_msgs/msg/Vector3` | `amr_perception` | `amr_control` |
| `/control/target_lane` | `std_msgs/msg/String` | `amr_control` | `amr_perception` |
| `/tof/range` | `sensor_msgs/msg/Range` | Gazebo Bridge / ESP32 (VL53L1X) | `amr_perception`, `amr_control` |
| `/obstacle/detected` | `std_msgs/msg/Bool` | `amr_perception` | `amr_control` |

## Build & Run (Simulation)
```bash
cd ~/autonomous_project
colcon build --symlink-install
source install/setup.bash

# Option A: Interactive menu (choose 1 for Task 1, or 2 for Task 2)
./run_sim.sh

# Option B: Separate launch files
ros2 launch amr_bringup task1.launch.py
ros2 launch amr_bringup task2.launch.py

# Manual keyboard test (disable autonomous motion first)
ros2 launch amr_bringup task2.launch.py enable_motion:=false
# Second terminal (English keyboard):
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Optional launch arguments: `rviz:=false`, `headless:=true`, `software_gl:=true` (for VMware), `enable_motion:=false`.

## Run on Real Hardware (ESP32 micro-ROS + ESP32-CAM)
```bash
# Terminal 1: Start micro-ROS UDP agent (listen for ESP32 on port 8888)
source ~/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

# Terminal 2: Digital Twin + Sensors check (safe: enable_motion:=false)
cd ~/autonomous_project && source install/setup.bash
ros2 launch amr_bringup bringup_real.launch.py cam_url:=http://<ESP32_CAM_IP>:81/stream

# Autonomous run (start slow at 0.30 m/s once sensors & teleop are verified):
ros2 launch amr_bringup bringup_real.launch.py task:=1 cam_url:=http://<ESP32_CAM_IP>:81/stream enable_motion:=true
ros2 launch amr_bringup bringup_real.launch.py task:=2 cam_url:=http://<ESP32_CAM_IP>:81/stream enable_motion:=true
```

## MATLAB / Simulink & Simscape Simulation
All MATLAB scripts, Simulink models (`amr_closed_loop_sim.slx`), 3D Simscape Multibody files (`amr_simscape_robot.slx`), CAD STEP parts, and simulation result plots are organized in [`matlab/`](matlab/README.md).
