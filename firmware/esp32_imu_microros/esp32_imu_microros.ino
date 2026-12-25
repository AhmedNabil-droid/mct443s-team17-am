/*
 * Team 17 AMR (MCT443s) - Task 1 IMU Integration (ESP32 Dev Module + MPU6050 + micro-ROS)
 *
 * Publishes:
 *   /imu/data  (sensor_msgs/msg/Imu, RELIABLE QoS, 50 Hz, frame_id: "imu_link")
 *
 * Wiring (Main I2C Bus - Wire, keeps GPIO 16/17 free for Hiwonder Motor Driver on Wire1):
 *   MPU6050 VCC -> ESP32 3V3
 *   MPU6050 GND -> ESP32 GND
 *   MPU6050 SDA -> ESP32 GPIO 21
 *   MPU6050 SCL -> ESP32 GPIO 22
 *   MPU6050 AD0 -> GND (I2C address 0x68)
 *
 * Arduino IDE Setup:
 *   1. Board: "ESP32 Dev Module" (esp32 by Espressif Systems, v2.0.x recommended with micro_ros_arduino)
 *   2. Library: micro_ros_arduino (Jazzy release zip from github.com/micro-ROS/micro_ros_arduino/releases)
 *   3. Edit WIFI_SSID, WIFI_PASS, and AGENT_IP below to match your laptop/WSL IP.
 *
 * Status LED (GPIO 2):
 *   - Fast blink (100 ms): Calibrating gyro bias (keep robot completely still!)
 *   - Slow blink (500 ms): Waiting for micro-ROS agent on WSL (udp4 --port 8888)
 *   - Solid ON:            Connected and publishing /imu/data at 50 Hz
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <math.h>
#include <esp_timer.h>

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>

// ===================== USER CONFIGURATION =====================
char WIFI_SSID[]  = "YOUR_WIFI_SSID";
char WIFI_PASS[]  = "YOUR_WIFI_PASSWORD";
char AGENT_IP[]   = "10.119.241.112";   // Laptop/WSL IP (check with `ip -4 addr show eth0`)
const uint16_t AGENT_PORT = 8888;

// I2C Bus 1 pins (matches firmware/README.md)
#define IMU_SDA_PIN         21
#define IMU_SCL_PIN         22
#define IMU_I2C_ADDR        0x68        // Use 0x69 if AD0 is tied to 3.3V

// Onboard blue LED on ESP32 Dev Module
#define STATUS_LED_PIN      2

// ROS REP-103 Axis Alignment (adjust if MPU6050 board is mounted rotated on the chassis):
// Desired robot frame: +X = Forward, +Y = Left, +Z = Up, +Yaw = Counter-Clockwise (left turn)
#define IMU_SWAP_XY         false       // Set true if sensor X/Y axes are rotated by 90 deg
#define IMU_SIGN_X          1.0f        // +1.0f or -1.0f
#define IMU_SIGN_Y          1.0f        // +1.0f or -1.0f
#define IMU_SIGN_Z          1.0f        // +1.0f or -1.0f

// Publishing & Calibration Settings
#define PUBLISH_PERIOD_MS   20          // 50 Hz (matches ekf.yaml frequency)
#define CALIB_SAMPLES       400         // ~2 seconds stationary gyro calibration
#define YAW_RATE_DEADBAND   0.004f      // rad/s (~0.23 deg/s) suppresses tiny stationary yaw drift
#define COMP_ALPHA          0.98f       // Complementary filter weight for roll/pitch
// ==============================================================

// MPU6050 Register Map
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

// Conversion factors: Accel +/-2g (16384 LSB/g), Gyro +/-500 deg/s (65.5 LSB/(deg/s))
static constexpr float ACCEL_SCALE = 9.80665f / 16384.0f;            // LSB -> m/s^2
static constexpr float GYRO_SCALE  = (M_PI / 180.0f) / 65.5f;        // LSB -> rad/s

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
static sensor_msgs__msg__Imu imu_msg;
static char imu_frame_id[] = "imu_link";

// High-resolution ROS 2 timestamp anchor (avoids 1s clock_gettime quantization on ESP32)
static int64_t sync_epoch_ns = 0;
static int64_t sync_esp_us   = 0;
static bool time_synced      = false;

// IMU State & Calibration
static bool imu_ok = false;
static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;
static float roll_rad    = 0.0f;
static float pitch_rad   = 0.0f;
static float yaw_rad     = 0.0f;
static unsigned long last_imu_us = 0;

// -------------------- MPU6050 Low-Level Driver --------------------
bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool mpuReadBytes(uint8_t start_reg, uint8_t* buf, size_t len) {
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(start_reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  size_t received = Wire.requestFrom((uint8_t)IMU_I2C_ADDR, (uint8_t)len);
  if (received != len) {
    return false;
  }
  for (size_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

bool mpuReadRaw(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  uint8_t raw[14];
  if (!mpuReadBytes(REG_ACCEL_XOUT_H, raw, 14)) {
    return false;
  }
  int16_t raw_ax = (int16_t)((raw[0]  << 8) | raw[1]);
  int16_t raw_ay = (int16_t)((raw[2]  << 8) | raw[3]);
  int16_t raw_az = (int16_t)((raw[4]  << 8) | raw[5]);
  // raw[6..7] is temperature (unused)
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
    ax = sy_a * IMU_SIGN_X;
    ay = sx_a * IMU_SIGN_Y;
    gx = sy_g * IMU_SIGN_X;
    gy = sx_g * IMU_SIGN_Y;
  } else {
    ax = sx_a * IMU_SIGN_X;
    ay = sy_a * IMU_SIGN_Y;
    gx = sx_g * IMU_SIGN_X;
    gy = sy_g * IMU_SIGN_Y;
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
    Serial.printf("[ERROR] MPU6050 not found at I2C 0x%02X (SDA=%d, SCL=%d)!\n",
                  IMU_I2C_ADDR, IMU_SDA_PIN, IMU_SCL_PIN);
    return false;
  }

  uint8_t who = 0;
  if (mpuReadBytes(REG_WHO_AM_I, &who, 1)) {
    Serial.printf("[OK] MPU6050 detected at 0x%02X (WHO_AM_I=0x%02X)\n", IMU_I2C_ADDR, who);
  }

  // Wake up sensor (clear sleep bit, use PLL with X-axis gyro reference)
  if (!mpuWriteReg(REG_PWR_MGMT_1, 0x01)) return false;
  delay(50);

  // DLPF = 3 (~44 Hz accel / ~42 Hz gyro bandwidth, 1 kHz internal rate) -> filters motor vibration
  mpuWriteReg(REG_CONFIG, 0x03);
  // Sample rate divider = 4 -> 1000 / (1 + 4) = 200 Hz internal update
  mpuWriteReg(REG_SMPLRT_DIV, 0x04);
  // Gyro +/-500 deg/s
  mpuWriteReg(REG_GYRO_CONFIG, 0x08);
  // Accel +/-2g
  mpuWriteReg(REG_ACCEL_CONFIG, 0x00);
  delay(100);

  Serial.println("[CAL] Keep robot completely STILL for ~2s (calibrating MPU6050 gyro bias)...");
  double sum_gx = 0.0, sum_gy = 0.0, sum_gz = 0.0;
  double sum_ax = 0.0, sum_ay = 0.0, sum_az = 0.0;
  int valid_count = 0;

  for (int i = 0; i < CALIB_SAMPLES; i++) {
    float ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) {
      sum_gx += gx;
      sum_gy += gy;
      sum_gz += gz;
      sum_ax += ax;
      sum_ay += ay;
      sum_az += az;
      valid_count++;
    }
    if ((i % 20) == 0) {
      digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
    }
    delay(5);
  }

  if (valid_count < 50) {
    Serial.println("[ERROR] Calibration failed: too few valid I2C samples.");
    return false;
  }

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

  Serial.printf("[OK] Gyro bias (rad/s): bx=%.5f by=%.5f bz=%.5f\n",
                gyro_bias_x, gyro_bias_y, gyro_bias_z);
  Serial.printf("[OK] Gravity check (m/s^2): ax=%.2f ay=%.2f az=%.2f (expect az ~ +9.81)\n",
                mean_ax, mean_ay, mean_az);
  return true;
}

void eulerToQuaternion(float roll, float pitch, float yaw,
                       double& qx, double& qy, double& qz, double& qw) {
  float cr = cosf(roll  * 0.5f);
  float sr = sinf(roll  * 0.5f);
  float cp = cosf(pitch * 0.5f);
  float sp = sinf(pitch * 0.5f);
  float cy = cosf(yaw   * 0.5f);
  float sy = sinf(yaw   * 0.5f);

  qw = (double)(cr * cp * cy + sr * sp * sy);
  qx = (double)(sr * cp * cy - cr * sp * sy);
  qy = (double)(cr * sp * cy + sr * cp * sy);
  qz = (double)(cr * cp * sy - sr * sp * cy);
}

// -------------------- Read MPU6050 & Publish /imu/data --------------------
void publishImuSample() {
  if (!imu_ok) return;

  float ax, ay, az, gx, gy, gz;
  if (!mpuReadRaw(ax, ay, az, gx, gy, gz)) {
    return;
  }

  unsigned long now_us = micros();
  float dt = (now_us - last_imu_us) * 1e-6f;
  last_imu_us = now_us;
  if (dt <= 0.0f || dt > 0.2f) {
    dt = PUBLISH_PERIOD_MS * 1e-3f;
  }

  // Bias-corrected angular velocity (rad/s)
  gx -= gyro_bias_x;
  gy -= gyro_bias_y;
  gz -= gyro_bias_z;

  // Complementary filter for roll & pitch
  float accel_roll  = atan2f(ay, az);
  float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  roll_rad  = COMP_ALPHA * (roll_rad  + gx * dt) + (1.0f - COMP_ALPHA) * accel_roll;
  pitch_rad = COMP_ALPHA * (pitch_rad + gy * dt) + (1.0f - COMP_ALPHA) * accel_pitch;

  // Gyro-integrated yaw with tiny stationary deadband
  float gz_for_yaw = (fabsf(gz) < YAW_RATE_DEADBAND) ? 0.0f : gz;
  yaw_rad += gz_for_yaw * dt;
  // Wrap yaw to [-pi, pi]
  if (yaw_rad >  M_PI) yaw_rad -= 2.0f * M_PI;
  if (yaw_rad < -M_PI) yaw_rad += 2.0f * M_PI;

  // Populate smooth microsecond-accurate ROS 2 timestamp synced with agent
  int64_t time_ns;
  if (time_synced) {
    time_ns = sync_epoch_ns + (esp_timer_get_time() - sync_esp_us) * 1000LL;
  } else {
    time_ns = esp_timer_get_time() * 1000LL;
  }
  imu_msg.header.stamp.sec     = (int32_t)(time_ns / 1000000000LL);
  imu_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

  eulerToQuaternion(roll_rad, pitch_rad, yaw_rad,
                    imu_msg.orientation.x,
                    imu_msg.orientation.y,
                    imu_msg.orientation.z,
                    imu_msg.orientation.w);

  imu_msg.angular_velocity.x = (double)gx;
  imu_msg.angular_velocity.y = (double)gy;
  imu_msg.angular_velocity.z = (double)gz;

  imu_msg.linear_acceleration.x = (double)ax;
  imu_msg.linear_acceleration.y = (double)ay;
  imu_msg.linear_acceleration.z = (double)az;

  (void)rcl_publish(&imu_pub, &imu_msg, NULL);
}

// -------------------- micro-ROS Entity Lifecycle --------------------
void initImuMessageStaticFields() {
  memset(&imu_msg, 0, sizeof(imu_msg));
  imu_msg.header.frame_id.data     = imu_frame_id;
  imu_msg.header.frame_id.size     = strlen(imu_frame_id);
  imu_msg.header.frame_id.capacity = sizeof(imu_frame_id);

  // Diagonal covariances required by robot_localization EKF
  imu_msg.orientation_covariance[0] = 0.01;
  imu_msg.orientation_covariance[4] = 0.01;
  imu_msg.orientation_covariance[8] = 0.02;

  imu_msg.angular_velocity_covariance[0] = 0.002;
  imu_msg.angular_velocity_covariance[4] = 0.002;
  imu_msg.angular_velocity_covariance[8] = 0.002;

  imu_msg.linear_acceleration_covariance[0] = 0.04;
  imu_msg.linear_acceleration_covariance[4] = 0.04;
  imu_msg.linear_acceleration_covariance[8] = 0.04;
}

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { return false; } }

bool createEntities() {
  allocator = rcl_get_default_allocator();
  memset(&support, 0, sizeof(support));
  memset(&node, 0, sizeof(node));
  memset(&imu_pub, 0, sizeof(imu_pub));

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_imu_node", "", &support));

  // BEST_EFFORT avoids 1000ms XRCE-DDS reliable ACK stalls over Wi-Fi UDP -> true 50 Hz!
  // Matches ekf_filter_node (BEST_EFFORT) and controller_node (qos_profile_sensor_data).
  RCCHECK(rclc_publisher_init_best_effort(
          &imu_pub,
          &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
          "/imu/data"));

  // Sync ESP32 clock with ROS 2 agent and anchor to 64-bit hardware esp_timer
  if (rmw_uros_sync_session(1000) == RMW_RET_OK && rmw_uros_epoch_synchronized()) {
    sync_epoch_ns = rmw_uros_epoch_nanos();
    sync_esp_us   = esp_timer_get_time();
    time_synced   = true;
  } else {
    time_synced   = false;
  }
  last_imu_us = micros();
  Serial.println("[OK] micro-ROS connected! Publishing /imu/data (BEST_EFFORT) at 50 Hz.");
  return true;
}

void destroyEntities() {
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  (void)rcl_publisher_fini(&imu_pub, &node);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

// -------------------- Arduino setup() & loop() --------------------
void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Team 17 ESP32 MPU6050 micro-ROS Node ===");

  initImuMessageStaticFields();
  imu_ok = initAndCalibrateMPU6050();
  if (!imu_ok) {
    Serial.println("[HALT] Fix MPU6050 wiring (SDA=21, SCL=22, VCC=3V3, GND=GND) and press RESET.");
    while (true) {
      digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
      delay(100);
    }
  }

  Serial.printf("[NET] Connecting to Wi-Fi '%s' -> micro-ROS Agent %s:%u\n",
                WIFI_SSID, AGENT_IP, AGENT_PORT);
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
  WiFi.setSleep(false);  // Low latency for real-time 50 Hz IMU stream
  Serial.print("[NET] ESP32 IP: ");
  Serial.println(WiFi.localIP());

  agent_state = WAITING_AGENT;
}

void loop() {
  static unsigned long last_ping_ms = 0;
  static unsigned long last_blink_ms = 0;
  static unsigned long last_pub_ms = 0;

  switch (agent_state) {
    case WAITING_AGENT:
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
        last_pub_ms = millis();
        last_ping_ms = millis();
        digitalWrite(STATUS_LED_PIN, HIGH);
      } else {
        destroyEntities();
        agent_state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      if (millis() - last_pub_ms >= PUBLISH_PERIOD_MS) {
        last_pub_ms = millis();
        publishImuSample();
      }
      if (millis() - last_ping_ms >= 10000) {
        last_ping_ms = millis();
        if (rmw_uros_ping_agent(200, 2) != RMW_RET_OK) {
          Serial.println("[WARN] Lost connection to micro-ROS agent, reconnecting...");
          agent_state = AGENT_DISCONNECTED;
        }
      }
      delay(1);
      break;

    case AGENT_DISCONNECTED:
      destroyEntities();
      digitalWrite(STATUS_LED_PIN, LOW);
      agent_state = WAITING_AGENT;
      break;
  }
}
