/*
 * ESP32 Main Controller - Hiwonder Motor Driver + MPU6050 IMU + TOF400F Laser Ranging
 * MCT443s Team 17 Autonomous Mobile Robot (Task 1 & Task 2 Hardware)
 *
 * Buses & Wiring:
 *   1) Wire1 (I2C Bus 2): GPIO 16 (SDA), GPIO 17 (SCL) -> Hiwonder Driver (0x34)
 *   2) Wire  (I2C Bus 1): GPIO 21 (SDA), GPIO 22 (SCL) -> MPU6050 IMU (0x68)
 *   3) Serial2 (UART2):   GPIO 18 (RX2) <- TOF400F TXD (Green)
 *                         GPIO 19 (TX2) -> TOF400F RXD (White)
 *                         TOF400F VIN -> 3V3 or 5V (Red), GND -> GND (Black)
 *                         (Uses TOF400F default 115200 baud Modbus-RTU mode)
 *
 * Motors (GA25-370 DC 12V):
 *   Left Wheel  -> M2 (LEFT_SIGN = -1)
 *   Right Wheel -> M4 (RIGHT_SIGN = +1)
 *
 * Wi-Fi UDP Port 4210 (connects to ROS 2 esp32_base_node.py on laptop):
 *   Incoming commands:
 *     "M <left> <right>"  -> wheel speeds [-50..50]
 *     "STOP"              -> stop motors immediately
 *     "PING"              -> reply "PONG" & register laptop endpoint
 *     "ZERO"              -> reset yaw & encoder reference
 *   Outgoing 50 Hz telemetry to laptop:
 *     "T <seq> <dt_ms> <d_left> <d_right> <ax> <ay> <az> <gx> <gy> <gz> <yaw> <bat_mv> <tof_mm>"
 */
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// ===================== WIFI & MOTOR SETTINGS =====================
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const uint16_t UDP_PORT = 4210;

// I2C Bus 2: Hiwonder Motor Driver
#define DRIVER_SDA_PIN  16
#define DRIVER_SCL_PIN  17

// I2C Bus 1: MPU6050 IMU
#define IMU_SDA_PIN     21
#define IMU_SCL_PIN     22

// UART2: TOF400F (default 115200 Modbus-RTU)
#define TOF_RX_PIN      18   // Connect to TOF400F TXD (Green wire)
#define TOF_TX_PIN      19   // Connect to TOF400F RXD (White wire)
#define TOF_LONG_RANGE  0    // 0 = High precision (30ms, up to 1.3m), 1 = Long range (200ms, up to 4.0m)

// Flip to +1 or -1 if a wheel spins/counts backward during bench test
#define LEFT_SIGN   -1   // M2 (Left wheel)
#define RIGHT_SIGN   1   // M4 (Right wheel)

// Flip to -1.0f if turning robot LEFT (CCW from above) gives negative gyro Z
#define IMU_Z_SIGN   1.0f

// Hiwonder 4-Ch Encoder Motor Driver I2C Registers (Address 0x34)
#define DRIVER_I2C_ADDR             0x34
#define ADC_BAT_ADDR                0
#define MOTOR_TYPE_ADDR             20
#define MOTOR_ENCODER_POLARITY_ADDR 21
#define MOTOR_FIXED_PWM_ADDR        31
#define MOTOR_FIXED_SPEED_ADDR      51
#define MOTOR_ENCODER_TOTAL_ADDR    60
#define MOTOR_TYPE_JGB              3   // GA25-370 / JGB geared encoder motors

// MPU6050 I2C Registers
#define MPU_ADDR_DEFAULT            0x68
#define MPU_ADDR_ALT                0x69
#define MPU_REG_SMPLRT_DIV          0x19
#define MPU_REG_CONFIG              0x1A
#define MPU_REG_GYRO_CONFIG         0x1B
#define MPU_REG_ACCEL_CONFIG        0x1C
#define MPU_REG_ACCEL_XOUT_H        0x3B
#define MPU_REG_PWR_MGMT_1          0x6B

#define TELEMETRY_PERIOD_MS         20   // 50 Hz loop (IMU + Encoders)
#define TOF_POLL_PERIOD_MS          40   // 25 Hz ToF polling (non-blocking)
#define WATCHDOG_TIMEOUT_MS         600  // Auto-stop if no UDP command for 0.6 s
// =================================================================

TwoWire DriverI2C = TwoWire(1);
WiFiUDP udp;

IPAddress laptopIP;
uint16_t laptopPort = 0;
bool hasLaptop = false;

uint8_t mpuAddr = MPU_ADDR_DEFAULT;
bool mpuReady = false;
float gxBias = 0.0f, gyBias = 0.0f, gzBias = 0.0f;
float imuYaw = 0.0f;

bool tofReady = false;
int32_t tofDistanceMm = -1;  // -1 = out of range / no valid target
unsigned long lastTofPollMs = 0;
unsigned long lastTofValidMs = 0;

int32_t prevLeftTicks = 0;
int32_t prevRightTicks = 0;
bool hasPrevEnc = false;

uint16_t batteryMv = 0;
uint32_t telemetrySeq = 0;
unsigned long lastTelemetryMs = 0;
unsigned long lastCmdMs = 0;
unsigned long lastBatMs = 0;
unsigned long lastPrintMs = 0;
bool motorsActive = false;

// ---------------- Hiwonder Motor Driver Helpers ----------------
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
  if (DriverI2C.endTransmission() != 0) {
    return false;
  }
  size_t received = DriverI2C.requestFrom((uint8_t)DRIVER_I2C_ADDR, (uint8_t)len);
  if (received < len) {
    return false;
  }
  for (size_t i = 0; i < len; i++) {
    buf[i] = DriverI2C.read();
  }
  return true;
}

bool readEncoders(int32_t& leftTotal, int32_t& rightTotal) {
  uint8_t raw[16];
  if (!readDriverBytes(MOTOR_ENCODER_TOTAL_ADDR, raw, 16)) {
    return false;
  }
  int32_t totals[4];
  memcpy(totals, raw, 16);
  leftTotal = totals[1] * LEFT_SIGN;    // M2
  rightTotal = totals[3] * RIGHT_SIGN;  // M4
  return true;
}

uint16_t readBatteryMv() {
  uint8_t raw[2];
  if (!readDriverBytes(ADC_BAT_ADDR, raw, 2)) {
    return batteryMv;
  }
  return (uint16_t)raw[0] | ((uint16_t)raw[1] << 8);
}

void setWheels(int8_t leftSpd, int8_t rightSpd) {
  leftSpd = constrain(leftSpd, -50, 50);
  rightSpd = constrain(rightSpd, -50, 50);

  // Array order: {M1, M2 (Left), M3, M4 (Right)}
  int8_t speeds[4] = {
    0,
    (int8_t)(leftSpd * LEFT_SIGN),
    0,
    (int8_t)(rightSpd * RIGHT_SIGN)
  };
  writeDriverBytes(MOTOR_FIXED_SPEED_ADDR, (const uint8_t*)speeds, 4);
  motorsActive = (leftSpd != 0 || rightSpd != 0);
}

void stopMotors() {
  int8_t zeros[4] = {0, 0, 0, 0};
  writeDriverBytes(MOTOR_FIXED_SPEED_ADDR, (const uint8_t*)zeros, 4);
  motorsActive = false;
}

// ---------------- MPU6050 IMU Helpers (Pure Wire.h) ----------------
bool writeMpuReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool readMpuRaw(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)14) < 14) {
    return false;
  }
  int16_t rawAx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAy = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAz = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read();  // skip temperature
  int16_t rawGx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawGy = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawGz = (int16_t)((Wire.read() << 8) | Wire.read());

  const float accelScale = 9.80665f / 16384.0f;           // +/- 2g
  const float gyroScale = (M_PI / 180.0f) / 65.5f;        // +/- 500 deg/s

  ax = rawAx * accelScale;
  ay = rawAy * accelScale;
  az = rawAz * accelScale;
  gx = rawGx * gyroScale;
  gy = rawGy * gyroScale;
  gz = (rawGz * gyroScale) * IMU_Z_SIGN;
  return true;
}

bool initAndCalibrateMPU6050() {
  uint8_t candidates[2] = {MPU_ADDR_DEFAULT, MPU_ADDR_ALT};
  bool found = false;
  for (int i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) {
      mpuAddr = candidates[i];
      found = true;
      break;
    }
  }
  if (!found) {
    Serial.println("[WARN] MPU6050 NOT found at 0x68/0x69 on GPIO 21/22!");
    return false;
  }

  writeMpuReg(MPU_REG_PWR_MGMT_1, 0x01);    // Wake up, PLL X-gyro clock
  delay(50);
  writeMpuReg(MPU_REG_CONFIG, 0x03);        // DLPF ~42 Hz
  writeMpuReg(MPU_REG_SMPLRT_DIV, 0x09);    // 100 Hz internal sample rate
  writeMpuReg(MPU_REG_GYRO_CONFIG, 0x08);   // +/- 500 deg/s
  writeMpuReg(MPU_REG_ACCEL_CONFIG, 0x00);  // +/- 2 g
  delay(50);

  Serial.println("[INFO] Calibrating MPU6050 gyro bias (keep robot still)...");
  const int N = 400;
  double sumGx = 0.0, sumGy = 0.0, sumGz = 0.0;
  int validCount = 0;
  for (int i = 0; i < N; i++) {
    float ax, ay, az, gx, gy, gz;
    if (readMpuRaw(ax, ay, az, gx, gy, gz)) {
      sumGx += gx;
      sumGy += gy;
      sumGz += gz;
      validCount++;
    }
    delay(2);
  }
  if (validCount > 0) {
    gxBias = (float)(sumGx / validCount);
    gyBias = (float)(sumGy / validCount);
    gzBias = (float)(sumGz / validCount);
  }
  imuYaw = 0.0f;
  Serial.printf("[OK] MPU6050 ready at 0x%02X | gzBias=%.5f rad/s\n", mpuAddr, gzBias);
  return true;
}

// ---------------- TOF400F Modbus-RTU Helpers (Serial2) ----------------
uint16_t modbusCRC16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      if (crc & 1) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

void sendTofModbusFrame(uint8_t func, uint16_t reg, uint16_t val) {
  uint8_t frame[8];
  frame[0] = 0x01;  // Default TOF400F slave ID
  frame[1] = func;
  frame[2] = (uint8_t)(reg >> 8);
  frame[3] = (uint8_t)(reg & 0xFF);
  frame[4] = (uint8_t)(val >> 8);
  frame[5] = (uint8_t)(val & 0xFF);
  uint16_t crc = modbusCRC16(frame, 6);
  frame[6] = (uint8_t)(crc & 0xFF);
  frame[7] = (uint8_t)(crc >> 8);
  Serial2.write(frame, 8);
}

bool parseTofModbusReply(int32_t& outMm) {
  // Expected 7-byte read reply: 01 03 02 HH LL CL CH
  uint8_t buf[32];
  int idx = 0;
  while (Serial2.available() > 0 && idx < (int)sizeof(buf)) {
    buf[idx++] = (uint8_t)Serial2.read();
  }
  for (int i = 0; i <= idx - 7; i++) {
    if (buf[i] == 0x01 && buf[i + 1] == 0x03 && buf[i + 2] == 0x02) {
      uint16_t crc = modbusCRC16(&buf[i], 5);
      if (buf[i + 5] == (uint8_t)(crc & 0xFF) && buf[i + 6] == (uint8_t)(crc >> 8)) {
        uint16_t dist = ((uint16_t)buf[i + 3] << 8) | (uint16_t)buf[i + 4];
        outMm = (dist >= 10 && dist <= 4000) ? (int32_t)dist : -1;
        return true;
      }
    }
  }
  return false;
}

bool initTOF400F() {
  Serial2.begin(115200, SERIAL_8N1, TOF_RX_PIN, TOF_TX_PIN);
  delay(50);

  // Set ranging mode (reg 0x0004: 0 = High precision 30ms/1.3m, 1 = Long range 200ms/4.0m)
  while (Serial2.available()) Serial2.read();
  sendTofModbusFrame(0x06, 0x0004, TOF_LONG_RANGE ? 0x0001 : 0x0000);
  delay(40);

  // Probe distance register 0x0010 up to 3 times
  for (int attempt = 0; attempt < 3; attempt++) {
    while (Serial2.available()) Serial2.read();
    sendTofModbusFrame(0x03, 0x0010, 0x0001);
    delay(50);
    int32_t mm = -1;
    if (parseTofModbusReply(mm)) {
      tofDistanceMm = mm;
      lastTofValidMs = millis();
      Serial.printf("[OK] TOF400F detected on Serial2 (RX=%d, TX=%d) | Mode=%s | d=%ld mm\n",
                    TOF_RX_PIN, TOF_TX_PIN,
                    TOF_LONG_RANGE ? "LongRange(4m)" : "HighPrecision(1.3m/30ms)",
                    (long)mm);
      return true;
    }
  }

  Serial.printf("[INFO] TOF400F not detected on Serial2 (RX=%d, TX=%d) -> Task 1 mode\n",
                TOF_RX_PIN, TOF_TX_PIN);
  return false;
}

void resetReferences() {
  imuYaw = 0.0f;
  int32_t l, r;
  if (readEncoders(l, r)) {
    prevLeftTicks = l;
    prevRightTicks = r;
    hasPrevEnc = true;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Team 17 ESP32 Base Controller (Hiwonder + MPU6050 + TOF400F) ===");

  // 1) Initialize Bus 2 (Wire1) for Hiwonder Motor Driver
  DriverI2C.begin(DRIVER_SDA_PIN, DRIVER_SCL_PIN, 100000);
  delay(150);
  DriverI2C.beginTransmission(DRIVER_I2C_ADDR);
  if (DriverI2C.endTransmission() == 0) {
    Serial.println("[OK] Hiwonder Motor Driver found at 0x34 (GPIO 16/17)");
  } else {
    Serial.println("[WARN] Hiwonder Motor Driver NOT found at 0x34! Check SDA(16)/SCL(17)/GND/12V.");
  }

  uint8_t motorType = MOTOR_TYPE_JGB;
  uint8_t polarity = 0;
  writeDriverBytes(MOTOR_TYPE_ADDR, &motorType, 1);
  delay(10);
  writeDriverBytes(MOTOR_ENCODER_POLARITY_ADDR, &polarity, 1);
  delay(50);
  stopMotors();

  // 2) Initialize Bus 1 (Wire) for MPU6050 IMU
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, 400000);
  delay(50);
  mpuReady = initAndCalibrateMPU6050();

  // 3) Initialize Serial2 for TOF400F laser sensor
  tofReady = initTOF400F();

  // Capture initial encoder baseline
  int32_t l, r;
  if (readEncoders(l, r)) {
    prevLeftTicks = l;
    prevRightTicks = r;
    hasPrevEnc = true;
  }
  batteryMv = readBatteryMv();

  // 4) Connect Wi-Fi & UDP
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  WiFi.setSleep(false);
  Serial.print("Connecting to Wi-Fi ");
  Serial.print(WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  Serial.println("\n[OK] Wi-Fi Connected!");
  udp.begin(UDP_PORT);
  Serial.print("READY! ESP32 IP: ");
  Serial.print(WiFi.localIP());
  Serial.print(" | UDP Port: ");
  Serial.println(UDP_PORT);

  lastTelemetryMs = millis();
  lastTofPollMs = millis();
  lastBatMs = millis();
  lastPrintMs = millis();
}

void handleUdpCommands() {
  int packetSize = udp.parsePacket();
  while (packetSize > 0) {
    char buf[96];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      laptopIP = udp.remoteIP();
      laptopPort = udp.remotePort();
      hasLaptop = true;

      if (strncmp(buf, "PING", 4) == 0) {
        udp.beginPacket(laptopIP, laptopPort);
        udp.print("PONG");
        udp.endPacket();
      } else if (strncmp(buf, "STOP", 4) == 0) {
        stopMotors();
      } else if (strncmp(buf, "ZERO", 4) == 0) {
        stopMotors();
        resetReferences();
      } else if (buf[0] == 'M') {
        int l = 0, r = 0;
        if (sscanf(buf + 1, "%d %d", &l, &r) == 2) {
          setWheels((int8_t)l, (int8_t)r);
          lastCmdMs = millis();
        }
      }
    }
    packetSize = udp.parsePacket();
  }
}

void loop() {
  handleUdpCommands();

  unsigned long now = millis();

  // Safety watchdog: stop if laptop stops sending commands
  if (motorsActive && (now - lastCmdMs > WATCHDOG_TIMEOUT_MS)) {
    stopMotors();
  }

  // Non-blocking 25 Hz TOF400F Modbus polling
  if (tofReady && (now - lastTofPollMs >= TOF_POLL_PERIOD_MS)) {
    lastTofPollMs = now;
    int32_t mm = -1;
    if (parseTofModbusReply(mm)) {
      tofDistanceMm = mm;
      lastTofValidMs = now;
    } else if (now - lastTofValidMs > 300) {
      tofDistanceMm = -1;
    }
    sendTofModbusFrame(0x03, 0x0010, 0x0001);
  }

  // Periodic 50 Hz sensor read + telemetry publish
  if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    unsigned long dtMs = now - lastTelemetryMs;
    float dt = dtMs * 0.001f;
    lastTelemetryMs = now;

    // 1) Read wheel encoder deltas
    int32_t dLeft = 0, dRight = 0;
    int32_t curLeft = 0, curRight = 0;
    if (readEncoders(curLeft, curRight)) {
      if (hasPrevEnc) {
        dLeft = curLeft - prevLeftTicks;
        dRight = curRight - prevRightTicks;
      }
      prevLeftTicks = curLeft;
      prevRightTicks = curRight;
      hasPrevEnc = true;
    }

    // 2) Read MPU6050 & integrate yaw
    float ax = 0.0f, ay = 0.0f, az = 9.80665f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    if (mpuReady && readMpuRaw(ax, ay, az, gx, gy, gz)) {
      gx -= gxBias;
      gy -= gyBias;
      gz -= gzBias;
      if (fabsf(gz) < 0.008f) {
        gz = 0.0f;
      }
      imuYaw += gz * dt;
      while (imuYaw > M_PI) imuYaw -= 2.0f * M_PI;
      while (imuYaw < -M_PI) imuYaw += 2.0f * M_PI;
    }

    // 3) Refresh battery voltage every 2 seconds
    if (now - lastBatMs >= 2000) {
      batteryMv = readBatteryMv();
      lastBatMs = now;
    }

    // 4) Send telemetry packet to laptop if connected
    if (hasLaptop) {
      char pkt[180];
      snprintf(
        pkt, sizeof(pkt),
        "T %lu %lu %ld %ld %.3f %.3f %.3f %.4f %.4f %.4f %.4f %u %ld\n",
        (unsigned long)(++telemetrySeq), dtMs, (long)dLeft, (long)dRight,
        ax, ay, az, gx, gy, gz, imuYaw, (unsigned int)batteryMv,
        (long)tofDistanceMm
      );
      udp.beginPacket(laptopIP, laptopPort);
      udp.print(pkt);
      udp.endPacket();
    }

    // 5) Helpful Serial monitor status every 2 seconds
    if (now - lastPrintMs >= 2000) {
      lastPrintMs = now;
      Serial.printf(
        "[STATUS] Enc L=%ld R=%ld | Yaw=%.1f deg | ToF=%ld mm | Bat=%.2f V | %s\n",
        (long)curLeft, (long)curRight, imuYaw * 180.0f / M_PI,
        (long)tofDistanceMm, batteryMv * 0.001f,
        hasLaptop ? "CONNECTED" : "WAITING"
      );
    }
  }

  delay(1);
}
