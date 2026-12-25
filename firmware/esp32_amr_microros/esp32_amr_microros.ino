/*
 * Team 17 AMR (MCT443s) - Unified Main Controller (ESP32 Dev Module + micro-ROS)
 * Combines:
 *   1) MPU6050 IMU       (I2C Bus 0: Wire,  SDA=21, SCL=22, addr=0x68) -> /imu/data     (50 Hz)
 *   2) Hiwonder Encoders (I2C Bus 1: Wire1, SDA=16, SCL=17, addr=0x34) -> /wheel/ticks  (25 Hz)
 *   3) Hiwonder Motors   (I2C Bus 1: Wire1, M2=Left, M4=Right)         <- /cmd_vel      (Twist)
 *
 * Why /wheel/ticks instead of /wheel/odom directly on ESP32?
 *   nav_msgs/Odometry is 720 bytes (> micro_ros_arduino 512-byte UDP MTU).
 *   Publishing compact 24-byte /wheel/ticks at 25 Hz (BEST_EFFORT) keeps Wi-Fi
 *   latency ultra-low with zero fragmentation; wheel_odom_node on the laptop
 *   converts /wheel/ticks -> /wheel/odom + /joint_states for EKF & RViz.
 *
 * Status LED (GPIO 2):
 *   - Fast blink (100 ms): Calibrating MPU6050 gyro bias (keep robot STILL!)
 *   - Slow blink (500 ms): Waiting for micro-ROS agent on WSL (udp4 --port 8888)
 *   - Solid ON:            Connected to micro-ROS agent
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <esp_timer.h>

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/range.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>

#include "tof_sensor.h"

// ===================== USER CONFIGURATION =====================
char WIFI_SSID[]  = "YOUR_WIFI_SSID";
char WIFI_PASS[]  = "YOUR_WIFI_PASSWORD";
char AGENT_IP[]   = "10.119.241.112";   // Laptop/WSL IP (check with `ip -4 addr show eth0`)
const uint16_t AGENT_PORT = 8888;

// --- Bus 0 (Wire): MPU6050 IMU ---
#define IMU_SDA_PIN         21
#define IMU_SCL_PIN         22
#define IMU_I2C_ADDR        0x68

// --- Bus 1 (Wire1): Hiwonder 4-Ch Motor Driver ---
#define DRIVER_SDA_PIN      16
#define DRIVER_SCL_PIN      17
#define DRIVER_I2C_ADDR     0x34

// --- Onboard LED ---
#define STATUS_LED_PIN      2

// --- Robot Mechanical Constants (matches amr_robot.urdf.xacro) ---
#define WHEEL_RADIUS_M      0.040f      // 80.0 mm diameter / 2
#define WHEEL_SEPARATION_M  0.244f      // 244 mm rear wheel track width
#define TICKS_PER_REV       1496.0f     // GA25-370 encoder ticks per wheel rev (tune via 1-rev test)
#define SPEED_SCALE         1.0f        // Fine-tune factor for Hiwonder MOTOR_FIXED_SPEED_ADDR
#define MAX_MOTOR_CMD       50          // Hiwonder safe closed-loop speed limit [-50..50]
#define WATCHDOG_TIMEOUT_MS 600         // Auto-stop if no /cmd_vel for 0.6 s

// --- Motor & Encoder Polarity (verified from esp32_motor_driver.ino) ---
#define LEFT_SIGN           -1          // M2 (Left wheel forward sign)
#define RIGHT_SIGN           1          // M4 (Right wheel forward sign)
#define LEFT_ENC_SIGN       -1          // Flip if left encoder counts negative when moving forward
#define RIGHT_ENC_SIGN       1          // Flip if right encoder counts negative when moving forward

// --- ROS REP-103 IMU Axis Alignment ---
// Desired: +X = Forward, +Y = Left, +Z = Up, +Yaw = Counter-Clockwise (turn left)
#define IMU_SWAP_XY         false
#define IMU_SIGN_X          1.0f
#define IMU_SIGN_Y          1.0f
#define IMU_SIGN_Z          1.0f

// --- Rates & Calibration ---
#define IMU_PERIOD_MS       20          // 50 Hz
#define TICKS_PERIOD_MS     40          // 25 Hz
#define TOF_PERIOD_MS       50          // 20 Hz
#define CALIB_SAMPLES       400         // ~2 seconds stationary calibration
#define YAW_RATE_DEADBAND   0.004f      // rad/s
#define COMP_ALPHA          0.98f
// ==============================================================

// MPU6050 Registers
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

// Hiwonder 4-Ch Motor Driver Registers
#define ADC_BAT_ADDR                0
#define MOTOR_TYPE_ADDR             20
#define MOTOR_ENCODER_POLARITY_ADDR 21
#define MOTOR_FIXED_PWM_ADDR        31
#define MOTOR_FIXED_SPEED_ADDR      51
#define MOTOR_ENCODER_TOTAL_ADDR    60
#define MOTOR_TYPE_JGB              3

static constexpr float ACCEL_SCALE = 9.80665f / 16384.0f;
static constexpr float GYRO_SCALE  = (M_PI / 180.0f) / 65.5f;
static constexpr float TICKS_PER_METER = TICKS_PER_REV / (2.0f * (float)M_PI * WHEEL_RADIUS_M);

// Use ESP32's built-in second hardware I2C instance (Wire1)
#define DriverI2C Wire1

// Fast non-blocking Wi-Fi UDP transport for micro-ROS:
// Always calls parsePacket() even when timeout == 0 so rclc_executor_spin_some(&executor, 0)
// receives /cmd_vel immediately WITHOUT triggering ESP32 micro_ros_arduino's 1-second wait bug!
static WiFiUDP amr_udp;

bool amrWifiOpen(struct uxrCustomTransport* transport) {
  struct micro_ros_agent_locator* locator = (struct micro_ros_agent_locator*)transport->args;
  amr_udp.begin(locator->port);
  return true;
}

bool amrWifiClose(struct uxrCustomTransport* transport) {
  (void)transport;
  amr_udp.stop();
  return true;
}

size_t amrWifiWrite(struct uxrCustomTransport* transport, const uint8_t* buf, size_t len, uint8_t* errcode) {
  (void)errcode;
  struct micro_ros_agent_locator* locator = (struct micro_ros_agent_locator*)transport->args;
  amr_udp.beginPacket(locator->address, locator->port);
  size_t sent = amr_udp.write(buf, len);
  amr_udp.endPacket();
  amr_udp.flush();
  return sent;
}

size_t amrWifiRead(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* errcode) {
  (void)transport;
  (void)errcode;
  int pkt = amr_udp.parsePacket();
  if (pkt == 0 && timeout > 0) {
    uint32_t start = millis();
    while ((int)(millis() - start) < timeout) {
      pkt = amr_udp.parsePacket();
      if (pkt > 0) break;
      delay(1);
    }
  }
  if (pkt <= 0) return 0;
  int readed = amr_udp.read(buf, len);
  return (readed < 0) ? 0 : (size_t)readed;
}

static void setupFastMicroRosWifi(char* ssid, char* pass, char* agent_ip, uint16_t agent_port) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass);
  WiFi.setSleep(false);
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  Serial.println();
  static struct micro_ros_agent_locator locator;
  locator.address.fromString(agent_ip);
  locator.port = agent_port;
  rmw_uros_set_custom_transport(
      false,
      (void*)&locator,
      amrWifiOpen,
      amrWifiClose,
      amrWifiWrite,
      amrWifiRead);
}

// micro-ROS State Machine
enum AgentState {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};
static AgentState agent_state = WAITING_AGENT;

// micro-ROS Entities
static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rcl_publisher_t imu_pub;
static rcl_publisher_t ticks_pub;
static rcl_publisher_t tof_pub;
static rcl_subscription_t cmd_vel_sub;
static rclc_executor_t executor;

static sensor_msgs__msg__Imu imu_msg;
static sensor_msgs__msg__Range tof_msg;
static geometry_msgs__msg__Vector3 ticks_msg;
static geometry_msgs__msg__Twist cmd_vel_msg;
static char imu_frame_id[] = "imu_link";
static char tof_frame_id[] = "tof_link";

// ToF Obstacle Sensor (VL53L1X / TOF400F on shared Wire GPIO 21/22)
static TofSensor tof_sensor;
static bool tof_ok = false;
static float last_tof_m = TofSensor::MAX_RANGE_M;

// High-resolution ROS 2 timestamp anchor
static int64_t sync_epoch_ns = 0;
static int64_t sync_esp_us   = 0;
static bool time_synced      = false;

// IMU State
static bool imu_ok = false;
static float gyro_bias_x = 0.0f, gyro_bias_y = 0.0f, gyro_bias_z = 0.0f;
static float roll_rad = 0.0f, pitch_rad = 0.0f, yaw_rad = 0.0f;
static unsigned long last_imu_us = 0;

// Motor Driver State
static bool driver_ok = false;
static bool motors_active = false;
static bool cmd_dirty = false;
static int8_t target_left_cmd = 0;
static int8_t target_right_cmd = 0;
static unsigned long last_cmd_ms = 0;
static float battery_volts = 0.0f;

// -------------------- Hiwonder Motor Driver I2C --------------------
bool writeDriverBytes(uint8_t reg, const uint8_t* data, size_t len) {
  DriverI2C.beginTransmission(DRIVER_I2C_ADDR);
  DriverI2C.write(reg);
  for (size_t i = 0; i < len; i++) {
    DriverI2C.write(data[i]);
  }
  return (DriverI2C.endTransmission() == 0);
}

bool readDriverBytes(uint8_t reg, uint8_t* buf, size_t len) {
  DriverI2C.beginTransmission(DRIVER_I2C_ADDR);
  DriverI2C.write(reg);
  if (DriverI2C.endTransmission(false) != 0) return false;
  size_t got = DriverI2C.requestFrom((uint8_t)DRIVER_I2C_ADDR, (uint8_t)len);
  if (got != len) return false;
  for (size_t i = 0; i < len; i++) {
    buf[i] = DriverI2C.read();
  }
  return true;
}

void setWheels(int8_t leftSpd, int8_t rightSpd) {
  if (!driver_ok) return;
  leftSpd  = constrain(leftSpd,  -MAX_MOTOR_CMD, MAX_MOTOR_CMD);
  rightSpd = constrain(rightSpd, -MAX_MOTOR_CMD, MAX_MOTOR_CMD);

  // Array order: {M1, M2 (Left), M3, M4 (Right)}
  int8_t speeds[4] = {
    0,
    (int8_t)(leftSpd * LEFT_SIGN),
    0,
    (int8_t)(rightSpd * RIGHT_SIGN)
  };
  writeDriverBytes(MOTOR_FIXED_SPEED_ADDR, (const uint8_t*)speeds, 4);
  motors_active = (leftSpd != 0 || rightSpd != 0);
}

void stopMotors() {
  target_left_cmd = 0;
  target_right_cmd = 0;
  cmd_dirty = false;
  if (!driver_ok) {
    motors_active = false;
    return;
  }
  int8_t zeros[4] = {0, 0, 0, 0};
  writeDriverBytes(MOTOR_FIXED_SPEED_ADDR, (const uint8_t*)zeros, 4);
  motors_active = false;
}

bool initMotorDriver() {
  DriverI2C.begin(DRIVER_SDA_PIN, DRIVER_SCL_PIN, 100000);
  DriverI2C.setTimeOut(50);
  delay(150);

  DriverI2C.beginTransmission(DRIVER_I2C_ADDR);
  if (DriverI2C.endTransmission() != 0) {
    Serial.println("[WARN] Hiwonder Motor Driver NOT found at 0x34 (GPIO 16/17). Check 12V battery & wiring.");
    return false;
  }

  uint8_t motorType = MOTOR_TYPE_JGB;
  uint8_t polarity  = 0;
  writeDriverBytes(MOTOR_TYPE_ADDR, &motorType, 1);
  delay(15);
  writeDriverBytes(MOTOR_ENCODER_POLARITY_ADDR, &polarity, 1);
  delay(100);

  driver_ok = true;
  stopMotors();

  uint8_t bat[2] = {0, 0};
  if (readDriverBytes(ADC_BAT_ADDR, bat, 2)) {
    uint16_t mv = (uint16_t)bat[0] | ((uint16_t)bat[1] << 8);
    battery_volts = mv / 1000.0f;
    Serial.printf("[OK] Hiwonder Motor Driver ready at 0x34 | Battery: %.2f V\n", battery_volts);
  } else {
    Serial.println("[OK] Hiwonder Motor Driver ready at 0x34");
  }
  return true;
}

// -------------------- MPU6050 I2C Driver --------------------
bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool mpuReadBytes(uint8_t start_reg, uint8_t* buf, size_t len) {
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(start_reg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t received = Wire.requestFrom((uint8_t)IMU_I2C_ADDR, (uint8_t)len);
  if (received != len) return false;
  for (size_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

bool mpuReadRaw(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  uint8_t raw[14];
  if (!mpuReadBytes(REG_ACCEL_XOUT_H, raw, 14)) return false;

  int16_t raw_ax = (int16_t)((raw[0]  << 8) | raw[1]);
  int16_t raw_ay = (int16_t)((raw[2]  << 8) | raw[3]);
  int16_t raw_az = (int16_t)((raw[4]  << 8) | raw[5]);
  int16_t raw_gx = (int16_t)((raw[8]  << 8) | raw[9]);
  int16_t raw_gy = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t raw_gz = (int16_t)((raw[12] << 8) | raw[13]);

  float sx_a = raw_ax * ACCEL_SCALE;
  float sy_a = raw_ay * ACCEL_SCALE;
  float sz_a = raw_az * ACCEL_SCALE;
  float sx_g = raw_gx * GYRO_SCALE;
  float sy_g = raw_gy * GYRO_SCALE;
  float sz_g = raw_gz * GYRO_SCALE;

  if (IMU_SWAP_XY) {
    ax = sy_a * IMU_SIGN_X;  ay = sx_a * IMU_SIGN_Y;
    gx = sy_g * IMU_SIGN_X;  gy = sx_g * IMU_SIGN_Y;
  } else {
    ax = sx_a * IMU_SIGN_X;  ay = sy_a * IMU_SIGN_Y;
    gx = sx_g * IMU_SIGN_X;  gy = sy_g * IMU_SIGN_Y;
  }
  az = sz_a * IMU_SIGN_Z;
  gz = sz_g * IMU_SIGN_Z;
  return true;
}

bool initAndCalibrateMPU6050() {
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, 100000);
  Wire.setTimeOut(50);
  delay(100);

  Wire.beginTransmission(IMU_I2C_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.printf("[ERROR] MPU6050 not found at 0x%02X (SDA=%d, SCL=%d)!\n",
                  IMU_I2C_ADDR, IMU_SDA_PIN, IMU_SCL_PIN);
    return false;
  }

  uint8_t who = 0;
  if (mpuReadBytes(REG_WHO_AM_I, &who, 1)) {
    Serial.printf("[OK] MPU6050 detected at 0x%02X (WHO_AM_I=0x%02X)\n", IMU_I2C_ADDR, who);
  }

  if (!mpuWriteReg(REG_PWR_MGMT_1, 0x01)) return false;
  delay(50);
  mpuWriteReg(REG_CONFIG, 0x04);        // ~20 Hz DLPF (stronger motor-vibration rejection!)
  mpuWriteReg(REG_SMPLRT_DIV, 0x04);    // 200 Hz internal
  mpuWriteReg(REG_GYRO_CONFIG, 0x08);   // +/-500 deg/s
  mpuWriteReg(REG_ACCEL_CONFIG, 0x00);  // +/-2g
  delay(100);

  Serial.println("[CAL] Keep robot completely STILL for ~2s (calibrating MPU6050)...");
  double sum_gx = 0.0, sum_gy = 0.0, sum_gz = 0.0;
  double sum_ax = 0.0, sum_ay = 0.0, sum_az = 0.0;
  int valid_count = 0;

  for (int i = 0; i < CALIB_SAMPLES; i++) {
    float ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) {
      sum_gx += gx; sum_gy += gy; sum_gz += gz;
      sum_ax += ax; sum_ay += ay; sum_az += az;
      valid_count++;
    }
    if ((i % 20) == 0) {
      digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
    }
    delay(5);
  }

  if (valid_count < 50) return false;

  gyro_bias_x = (float)(sum_gx / valid_count);
  gyro_bias_y = (float)(sum_gy / valid_count);
  gyro_bias_z = (float)(sum_gz / valid_count);

  float mean_ax = (float)(sum_ax / valid_count);
  float mean_ay = (float)(sum_ay / valid_count);
  float mean_az = (float)(sum_az / valid_count);

  roll_rad  = atan2f(mean_ay, mean_az);
  pitch_rad = atan2f(-mean_ax, sqrtf(mean_ay * mean_ay + mean_az * mean_az));
  yaw_rad   = 0.0f;
  last_imu_us = micros();

  Serial.printf("[OK] Gyro bias (rad/s): bx=%.5f by=%.5f bz=%.5f | az=%.2f\n",
                gyro_bias_x, gyro_bias_y, gyro_bias_z, mean_az);
  return true;
}

void eulerToQuaternion(float roll, float pitch, float yaw,
                       double& qx, double& qy, double& qz, double& qw) {
  float cr = cosf(roll * 0.5f),  sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  float cy = cosf(yaw * 0.5f),   sy = sinf(yaw * 0.5f);

  qw = (double)(cr * cp * cy + sr * sp * sy);
  qx = (double)(sr * cp * cy - cr * sp * sy);
  qy = (double)(cr * sp * cy + sr * cp * sy);
  qz = (double)(cr * cp * sy - sr * sp * cy);
}

// -------------------- ROS 2 Callbacks & Publishers --------------------
void cmdVelCallback(const void* msgin) {
  const geometry_msgs__msg__Twist* msg = (const geometry_msgs__msg__Twist*)msgin;
  float v = (float)msg->linear.x;
  float w = (float)msg->angular.z;

  if (fabsf(v) < 1e-4f && fabsf(w) < 1e-4f) {
    target_left_cmd  = 0;
    target_right_cmd = 0;
  } else {
    float v_left  = v - 0.5f * w * WHEEL_SEPARATION_M;
    float v_right = v + 0.5f * w * WHEEL_SEPARATION_M;

    // Hiwonder MOTOR_FIXED_SPEED_ADDR = encoder pulses per 10 ms (= ticks/s * 0.01)
    int l_cmd = (int)lroundf(v_left  * TICKS_PER_METER * 0.01f * SPEED_SCALE);
    int r_cmd = (int)lroundf(v_right * TICKS_PER_METER * 0.01f * SPEED_SCALE);

    target_left_cmd  = (int8_t)constrain(l_cmd, -MAX_MOTOR_CMD, MAX_MOTOR_CMD);
    target_right_cmd = (int8_t)constrain(r_cmd, -MAX_MOTOR_CMD, MAX_MOTOR_CMD);
  }
  cmd_dirty = true;
  last_cmd_ms = millis();
}

void wakeMPU6050Registers() {
  mpuWriteReg(REG_PWR_MGMT_1, 0x01);
  delay(2);
  mpuWriteReg(REG_CONFIG, 0x04);        // ~20 Hz DLPF (stronger motor-vibration rejection!)
  mpuWriteReg(REG_SMPLRT_DIV, 0x04);    // 200 Hz internal
  mpuWriteReg(REG_GYRO_CONFIG, 0x08);   // +/-500 deg/s
  mpuWriteReg(REG_ACCEL_CONFIG, 0x00);  // +/-2g
}

void publishImuSample() {
  if (!imu_ok) return;

  float ax, ay, az, gx, gy, gz;
  if (!mpuReadRaw(ax, ay, az, gx, gy, gz)) return;

  // Auto-recovery: if motor voltage dip puts MPU6050 into sleep (all-zero readings), wake it!
  static uint8_t zero_streak = 0;
  if (fabsf(ax) < 0.05f && fabsf(ay) < 0.05f && fabsf(az) < 0.05f) {
    if (++zero_streak >= 5) {
      zero_streak = 0;
      wakeMPU6050Registers();
      Serial.println("[WARN] MPU6050 slept/reset (power dip) — auto-woke registers!");
    }
    return;  // Never publish bogus all-zero gyro/accel frames!
  }
  zero_streak = 0;

  unsigned long now_us = micros();
  float dt = (now_us - last_imu_us) * 1e-6f;
  last_imu_us = now_us;
  if (dt <= 0.0f || dt > 0.2f) dt = IMU_PERIOD_MS * 1e-3f;

  // Gentle online thermal bias tracking while motors are stopped & robot is still
  if (!motors_active && fabsf(gz - gyro_bias_z) < 0.04f) {
    gyro_bias_x = 0.995f * gyro_bias_x + 0.005f * gx;
    gyro_bias_y = 0.995f * gyro_bias_y + 0.005f * gy;
    gyro_bias_z = 0.995f * gyro_bias_z + 0.005f * gz;
  }

  gx -= gyro_bias_x;
  gy -= gyro_bias_y;
  gz -= gyro_bias_z;

  // Software low-pass filter on gyro yaw-rate (rejects motor vibration before control)
  static float gz_filt = 0.0f;
  gz_filt = 0.30f * gz + 0.70f * gz_filt;

  float accel_roll  = atan2f(ay, az);
  float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  roll_rad  = COMP_ALPHA * (roll_rad  + gx * dt) + (1.0f - COMP_ALPHA) * accel_roll;
  pitch_rad = COMP_ALPHA * (pitch_rad + gy * dt) + (1.0f - COMP_ALPHA) * accel_pitch;

  float gz_for_yaw = (fabsf(gz_filt) < 0.008f) ? 0.0f : gz_filt;
  yaw_rad += gz_for_yaw * dt;
  if (yaw_rad >  M_PI) yaw_rad -= 2.0f * M_PI;
  if (yaw_rad < -M_PI) yaw_rad += 2.0f * M_PI;

  int64_t time_ns = time_synced
      ? (sync_epoch_ns + (esp_timer_get_time() - sync_esp_us) * 1000LL)
      : (esp_timer_get_time() * 1000LL);
  imu_msg.header.stamp.sec     = (int32_t)(time_ns / 1000000000LL);
  imu_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

  eulerToQuaternion(roll_rad, pitch_rad, yaw_rad,
                    imu_msg.orientation.x,
                    imu_msg.orientation.y,
                    imu_msg.orientation.z,
                    imu_msg.orientation.w);

  imu_msg.angular_velocity.x = (double)gx;
  imu_msg.angular_velocity.y = (double)gy;
  imu_msg.angular_velocity.z = (double)gz_filt;

  imu_msg.linear_acceleration.x = (double)ax;
  imu_msg.linear_acceleration.y = (double)ay;
  imu_msg.linear_acceleration.z = (double)az;

  (void)rcl_publish(&imu_pub, &imu_msg, NULL);
}

void publishWheelTicks() {
  if (driver_ok) {
    int32_t enc[4] = {0, 0, 0, 0};
    if (readDriverBytes(MOTOR_ENCODER_TOTAL_ADDR, (uint8_t*)enc, 16)) {
      ticks_msg.x = (double)(enc[1] * LEFT_ENC_SIGN);   // M2 (Left wheel)
      ticks_msg.y = (double)(enc[3] * RIGHT_ENC_SIGN);  // M4 (Right wheel)
    }
    // Read battery voltage occasionally (every ~2 seconds = 50 calls at 25 Hz)
    static uint8_t bat_div = 0;
    if (++bat_div >= 50) {
      bat_div = 0;
      uint8_t bat[2] = {0, 0};
      if (readDriverBytes(ADC_BAT_ADDR, bat, 2)) {
        uint16_t mv = (uint16_t)bat[0] | ((uint16_t)bat[1] << 8);
        battery_volts = mv / 1000.0f;
      }
    }
  } else {
    ticks_msg.x = 0.0;
    ticks_msg.y = 0.0;
  }
  ticks_msg.z = (double)battery_volts;
  (void)rcl_publish(&ticks_pub, &ticks_msg, NULL);
}

void publishTofRange() {
  last_tof_m = tof_ok ? tof_sensor.readMeters() : TofSensor::MAX_RANGE_M;

  int64_t time_ns = time_synced
      ? (sync_epoch_ns + (esp_timer_get_time() - sync_esp_us) * 1000LL)
      : (esp_timer_get_time() * 1000LL);
  tof_msg.header.stamp.sec     = (int32_t)(time_ns / 1000000000LL);
  tof_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);
  tof_msg.range                = last_tof_m;

  (void)rcl_publish(&tof_pub, &tof_msg, NULL);
}

// -------------------- micro-ROS Entity Lifecycle --------------------
void initStaticMessages() {
  memset(&imu_msg, 0, sizeof(imu_msg));
  imu_msg.header.frame_id.data     = imu_frame_id;
  imu_msg.header.frame_id.size     = strlen(imu_frame_id);
  imu_msg.header.frame_id.capacity = sizeof(imu_frame_id);

  imu_msg.orientation_covariance[0] = 0.01;
  imu_msg.orientation_covariance[4] = 0.01;
  imu_msg.orientation_covariance[8] = 0.02;

  imu_msg.angular_velocity_covariance[0] = 0.002;
  imu_msg.angular_velocity_covariance[4] = 0.002;
  imu_msg.angular_velocity_covariance[8] = 0.002;

  imu_msg.linear_acceleration_covariance[0] = 0.04;
  imu_msg.linear_acceleration_covariance[4] = 0.04;
  imu_msg.linear_acceleration_covariance[8] = 0.04;

  memset(&tof_msg, 0, sizeof(tof_msg));
  tof_msg.header.frame_id.data     = tof_frame_id;
  tof_msg.header.frame_id.size     = strlen(tof_frame_id);
  tof_msg.header.frame_id.capacity = sizeof(tof_frame_id);
  tof_msg.radiation_type           = sensor_msgs__msg__Range__INFRARED;
  tof_msg.field_of_view            = TofSensor::FOV_RAD;
  tof_msg.min_range                = TofSensor::MIN_RANGE_M;
  tof_msg.max_range                = TofSensor::MAX_RANGE_M;
  tof_msg.range                    = TofSensor::MAX_RANGE_M;

  memset(&ticks_msg, 0, sizeof(ticks_msg));
  memset(&cmd_vel_msg, 0, sizeof(cmd_vel_msg));
}

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { return false; } }

bool createEntities() {
  allocator = rcl_get_default_allocator();
  memset(&support, 0, sizeof(support));
  memset(&node, 0, sizeof(node));
  memset(&imu_pub, 0, sizeof(imu_pub));
  memset(&ticks_pub, 0, sizeof(ticks_pub));
  memset(&tof_pub, 0, sizeof(tof_pub));
  memset(&cmd_vel_sub, 0, sizeof(cmd_vel_sub));
  memset(&executor, 0, sizeof(executor));

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_amr_node", "", &support));

  RCCHECK(rclc_publisher_init_best_effort(
          &imu_pub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
          "/imu/data"));

  RCCHECK(rclc_publisher_init_best_effort(
          &ticks_pub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
          "/wheel/ticks"));

  RCCHECK(rclc_publisher_init_best_effort(
          &tof_pub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
          "/tof/range"));

  RCCHECK(rclc_subscription_init_best_effort(
          &cmd_vel_sub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
          "/cmd_vel"));

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(
          &executor, &cmd_vel_sub, &cmd_vel_msg, &cmdVelCallback, ON_NEW_DATA));

  if (rmw_uros_sync_session(1000) == RMW_RET_OK && rmw_uros_epoch_synchronized()) {
    sync_epoch_ns = rmw_uros_epoch_nanos();
    sync_esp_us   = esp_timer_get_time();
    time_synced   = true;
  } else {
    time_synced   = false;
  }
  last_imu_us = micros();
  Serial.println("[OK] micro-ROS connected! /imu/data (50Hz) + /wheel/ticks (25Hz) + /tof/range (20Hz) + /cmd_vel");
  return true;
}

void destroyEntities() {
  stopMotors();
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  (void)rcl_publisher_fini(&imu_pub, &node);
  (void)rcl_publisher_fini(&ticks_pub, &node);
  (void)rcl_publisher_fini(&tof_pub, &node);
  (void)rcl_subscription_fini(&cmd_vel_sub, &node);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

// -------------------- setup() & loop() --------------------
void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Team 17 Unified ESP32 AMR micro-ROS Controller ===");

  initStaticMessages();
  imu_ok = initAndCalibrateMPU6050();
  if (!imu_ok) {
    Serial.println("[WARN] Running WITHOUT IMU! Check MPU6050 wiring (SDA=21, SCL=22, 3V3, GND).");
  }
  tof_ok = tof_sensor.begin(Wire);
  initMotorDriver();

  Serial.printf("[NET] Connecting to Wi-Fi '%s' -> micro-ROS Agent %s:%u",
                WIFI_SSID, AGENT_IP, AGENT_PORT);
  setupFastMicroRosWifi(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
  Serial.print("[NET] ESP32 IP: ");
  Serial.println(WiFi.localIP());

  agent_state = WAITING_AGENT;
}

void loop() {
  static unsigned long last_ping_ms  = 0;
  static unsigned long last_blink_ms = 0;
  static unsigned long last_imu_ms   = 0;
  static unsigned long last_ticks_ms = 0;
  static unsigned long last_tof_ms   = 0;

  switch (agent_state) {
    case WAITING_AGENT:
      stopMotors();
      if (millis() - last_blink_ms >= 500) {
        last_blink_ms = millis();
        digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
      }
      if (millis() - last_ping_ms >= 500) {
        last_ping_ms = millis();
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
          agent_state = AGENT_AVAILABLE;
        }
      }
      break;

    case AGENT_AVAILABLE:
      if (createEntities()) {
        agent_state = AGENT_CONNECTED;
        unsigned long now = millis();
        last_imu_ms = now;
        last_ticks_ms = now;
        last_tof_ms = now;
        last_ping_ms = now;
        digitalWrite(STATUS_LED_PIN, HIGH);
      } else {
        destroyEntities();
        agent_state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED: {
      // 1) Non-blocking poll for /cmd_vel (timeout=0 avoids 1-second uxr_millis wait!)
      rclc_executor_spin_some(&executor, 0);

      unsigned long now = millis();

      // 2) Apply latest motor command or trigger safety watchdog
      if (cmd_dirty) {
        cmd_dirty = false;
        setWheels(target_left_cmd, target_right_cmd);
      } else if (motors_active && (now - last_cmd_ms > WATCHDOG_TIMEOUT_MS)) {
        stopMotors();
      }

      // 3) Publish IMU at 50 Hz
      if (now - last_imu_ms >= IMU_PERIOD_MS) {
        last_imu_ms = now;
        publishImuSample();
      }

      // 4) Publish wheel encoder ticks at 25 Hz
      if (now - last_ticks_ms >= TICKS_PERIOD_MS) {
        last_ticks_ms = now;
        publishWheelTicks();
      }

      // 4b) Publish ToF obstacle distance at 20 Hz
      if (now - last_tof_ms >= TOF_PERIOD_MS) {
        last_tof_ms = now;
        publishTofRange();
      }

      // 5) Print live status every 2 s on Serial Monitor
      static unsigned long last_stat_ms = 0;
      if (now - last_stat_ms >= 2000) {
        last_stat_ms = now;
        Serial.printf("[STAT] imu=%d tof=%d(%.2fm) drv=%d bat=%.2fV L=%.0f R=%.0f yaw=%.1fdeg cmd=(%d,%d)\n",
                      imu_ok ? 1 : 0, tof_ok ? 1 : 0, last_tof_m, driver_ok ? 1 : 0, battery_volts,
                      ticks_msg.x, ticks_msg.y, yaw_rad * 57.2958f,
                      (int)target_left_cmd, (int)target_right_cmd);
      }

      // 6) Periodic agent liveness check (every 10 s)
      if (now - last_ping_ms >= 10000) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(200, 2) != RMW_RET_OK) {
          Serial.println("[WARN] Lost connection to micro-ROS agent! Stopping motors...");
          agent_state = AGENT_DISCONNECTED;
        }
      }
      delay(1);
      break;
    }

    case AGENT_DISCONNECTED:
      destroyEntities();
      digitalWrite(STATUS_LED_PIN, LOW);
      agent_state = WAITING_AGENT;
      break;
  }
}
