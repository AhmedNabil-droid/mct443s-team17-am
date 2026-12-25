/*
 * tof_sensor.h — Non-blocking ToF Distance Sensor Header (VL53L1X / TOF400F)
 * Team 17 AMR (MCT443s) — Task 2 Obstacle Avoidance
 *
 * Wiring (shared I2C Bus 0 with MPU6050 on Wire):
 *   ToF VCC -> ESP32 3V3 (or 5V for TOF400F)
 *   ToF GND -> ESP32 GND
 *   ToF SDA -> ESP32 GPIO 21
 *   ToF SCL -> ESP32 GPIO 22
 *
 * Auto-detects:
 *   1) Standard VL53L1X I2C (0x29, Model ID 0xEA) via Pololu VL53L1X library (non-blocking)
 *   2) TOF400F onboard-MCU I2C mode (0x29 or 0x52, register 0x0010 distance in mm)
 */
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>

class TofSensor {
 public:
  static constexpr float MIN_RANGE_M = 0.04f;
  static constexpr float MAX_RANGE_M = 4.00f;
  static constexpr float FOV_RAD     = 0.4712f;  // ~27 degrees VL53L1X FoV

  bool begin(TwoWire& bus) {
    bus_ = &bus;
    mode_ = MODE_NONE;
    last_range_m_ = MAX_RANGE_M;

    // 1) Check 0x29 (standard VL53L1X or TOF400F I2C address)
    if (probeAddress(0x29)) {
      uint8_t model_id = readReg16_8(0x29, 0x010F);
      if (model_id == 0xEA) {
        vl53_.setBus(&bus);
        vl53_.setAddress(0x29);
        vl53_.setTimeout(50);
        if (vl53_.init()) {
          vl53_.setDistanceMode(VL53L1X::Long);
          vl53_.setMeasurementTimingBudget(40000);  // 40 ms budget
          vl53_.startContinuous(45);                // ~22 Hz continuous non-blocking
          mode_ = MODE_VL53L1X;
          addr_ = 0x29;
          Serial.println("[OK] ToF VL53L1X detected at 0x29 (Long mode, ~22 Hz)");
          return true;
        }
      }
      // Fallback: TOF400F MCU I2C mode at 0x29
      mode_ = MODE_TOF400F_MCU;
      addr_ = 0x29;
      Serial.printf("[OK] TOF400F MCU I2C detected at 0x29 (id=0x%02X)\n", model_id);
      return true;
    }

    // 2) Check 0x52 (alternative 7-bit I2C address on some TOF400F MCU modules)
    if (probeAddress(0x52)) {
      mode_ = MODE_TOF400F_MCU;
      addr_ = 0x52;
      Serial.println("[OK] TOF400F MCU I2C detected at 0x52");
      return true;
    }

    Serial.println("[WARN] ToF sensor NOT found on Wire (GPIO 21/22, tried 0x29/0x52). Publishing 4.0m.");
    return false;
  }

  bool isOk() const { return mode_ != MODE_NONE; }

  const char* modeName() const {
    if (mode_ == MODE_VL53L1X) return "VL53L1X";
    if (mode_ == MODE_TOF400F_MCU) return "TOF400F";
    return "NONE";
  }

  // Non-blocking read: updates cached distance in meters [0.04 .. 4.00]
  float readMeters() {
    if (mode_ == MODE_VL53L1X) {
      if (vl53_.dataReady()) {
        uint16_t mm = vl53_.read(false);  // non-blocking!
        if (!vl53_.timeoutOccurred()) {
          if (vl53_.ranging_data.range_status == VL53L1X::RangeValid &&
              mm >= 40 && mm <= 4000) {
            last_range_m_ = mm * 0.001f;
          } else {
            last_range_m_ = MAX_RANGE_M;  // Clear / no obstacle in range
          }
        }
      }
      return last_range_m_;
    }

    if (mode_ == MODE_TOF400F_MCU && bus_ != nullptr) {
      uint16_t mm = 0;
      if (readMcuDistanceMm(addr_, mm)) {
        if (mm >= 40 && mm <= 4000) {
          last_range_m_ = mm * 0.001f;
        } else {
          last_range_m_ = MAX_RANGE_M;
        }
      }
      return last_range_m_;
    }

    return MAX_RANGE_M;
  }

 private:
  enum TofMode { MODE_NONE = 0, MODE_VL53L1X = 1, MODE_TOF400F_MCU = 2 };

  bool probeAddress(uint8_t addr) {
    bus_->beginTransmission(addr);
    return (bus_->endTransmission() == 0);
  }

  uint8_t readReg16_8(uint8_t addr, uint16_t reg) {
    bus_->beginTransmission(addr);
    bus_->write((uint8_t)(reg >> 8));
    bus_->write((uint8_t)(reg & 0xFF));
    if (bus_->endTransmission(false) != 0) return 0;
    if (bus_->requestFrom(addr, (uint8_t)1) != 1) return 0;
    return bus_->read();
  }

  bool readMcuDistanceMm(uint8_t addr, uint16_t& mm_out) {
    // TOF400F MCU I2C distance register: 0x0010 (2 bytes big-endian, mm)
    bus_->beginTransmission(addr);
    bus_->write((uint8_t)0x00);
    bus_->write((uint8_t)0x10);
    if (bus_->endTransmission(false) != 0) return false;
    if (bus_->requestFrom(addr, (uint8_t)2) != 2) return false;
    uint8_t hi = bus_->read();
    uint8_t lo = bus_->read();
    mm_out = ((uint16_t)hi << 8) | lo;
    return true;
  }

  TwoWire* bus_ = nullptr;
  VL53L1X vl53_;
  TofMode mode_ = MODE_NONE;
  uint8_t addr_ = 0x29;
  float last_range_m_ = MAX_RANGE_M;
};
