/*
 * ESP32 Main Controller - Hiwonder 4-Ch Encoder Motor Driver (GA25-370 12V)
 * Uses ESP32 SECOND I2C bus (Wire1 on GPIO 16=SDA, GPIO 17=SCL) so the main
 * I2C bus (GPIO 21/22) stays 100% free for the IMU!
 *
 * Wiring:
 *   Hiwonder IIC SDA  -> ESP32 GPIO 16
 *   Hiwonder IIC SCL  -> ESP32 GPIO 17
 *   Hiwonder IIC GND  -> ESP32 GND
 *   Hiwonder Power    -> 12V Battery (+ / -)
 *   Left Wheel        -> M2
 *   Right Wheel       -> M4
 *
 * Wi-Fi UDP Control Port: 4210
 *   Commands: "M <left> <right>" (range -50..50), "STOP", "PING"
 */
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// ===================== WIFI & MOTOR SETTINGS =====================
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const uint16_t UDP_PORT = 4210;

// Second hardware I2C bus (keeps GPIO 21/22 completely free for IMU!)
#define DRIVER_SDA_PIN  16
#define DRIVER_SCL_PIN  17

// Flip to +1 or -1 if a wheel spins backward during wheels-in-air test
#define LEFT_SIGN   -1   // M2 (Left wheel)
#define RIGHT_SIGN   1   // M4 (Right wheel)

// Hiwonder 4-Ch Encoder Motor Driver I2C Registers (Address 0x34)
#define DRIVER_I2C_ADDR             0x34
#define MOTOR_TYPE_ADDR             20
#define MOTOR_ENCODER_POLARITY_ADDR 21
#define MOTOR_FIXED_PWM_ADDR        31
#define MOTOR_FIXED_SPEED_ADDR      51
#define MOTOR_TYPE_JGB              3   // Fits GA25-370 / JGB geared encoder motors

#define WATCHDOG_TIMEOUT_MS         600 // Auto-stop if no UDP command for 0.6s
// =================================================================

TwoWire DriverI2C = TwoWire(1);
WiFiUDP udp;

unsigned long lastCmdMs = 0;
bool motorsActive = false;

bool writeDriverBytes(uint8_t reg, const uint8_t* data, size_t len) {
  DriverI2C.beginTransmission(DRIVER_I2C_ADDR);
  DriverI2C.write(reg);
  for (size_t i = 0; i < len; i++) {
    DriverI2C.write(data[i]);
  }
  return (DriverI2C.endTransmission() == 0);
}

void setWheels(int8_t leftSpd, int8_t rightSpd) {
  leftSpd  = constrain(leftSpd,  -50, 50);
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

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Team 17 ESP32 Motor Controller (Wire1 I2C) ===");

  // Initialize second I2C bus for Hiwonder driver
  DriverI2C.begin(DRIVER_SDA_PIN, DRIVER_SCL_PIN, 100000);
  delay(200);

  // Check if Hiwonder driver responds at 0x34
  DriverI2C.beginTransmission(DRIVER_I2C_ADDR);
  if (DriverI2C.endTransmission() == 0) {
    Serial.println("[OK] Hiwonder Motor Driver found at I2C 0x34 (GPIO 16/17)!");
  } else {
    Serial.println("[WARN] Hiwonder Motor Driver NOT found at 0x34! Check SDA(16)/SCL(17)/GND/Battery.");
  }

  // Configure motor type & encoder polarity (per Hiwonder manual)
  uint8_t motorType = MOTOR_TYPE_JGB;
  uint8_t polarity  = 0;
  writeDriverBytes(MOTOR_TYPE_ADDR, &motorType, 1);
  delay(10);
  writeDriverBytes(MOTOR_ENCODER_POLARITY_ADDR, &polarity, 1);
  delay(100);
  stopMotors();

  // Connect to Hotspot M52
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
  Serial.print("READY! ESP32 Motor IP: ");
  Serial.print(WiFi.localIP());
  Serial.print(" | UDP Port: ");
  Serial.println(UDP_PORT);
}

void loop() {
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    char buf[64];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      if (strncmp(buf, "PING", 4) == 0) {
        udp.beginPacket(udp.remoteIP(), udp.remotePort());
        udp.print("PONG");
        udp.endPacket();
      } else if (strncmp(buf, "STOP", 4) == 0) {
        stopMotors();
      } else if (buf[0] == 'M') {
        int l = 0, r = 0;
        if (sscanf(buf + 1, "%d %d", &l, &r) == 2) {
          setWheels((int8_t)l, (int8_t)r);
          lastCmdMs = millis();
        }
      }
    }
  }

  // Safety watchdog: stop if laptop stops sending commands
  if (motorsActive && (millis() - lastCmdMs > WATCHDOG_TIMEOUT_MS)) {
    stopMotors();
  }
  delay(2);
}
