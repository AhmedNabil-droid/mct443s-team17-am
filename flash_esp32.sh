#!/usr/bin/env bash
set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUINO_CLI="${HOME}/.local/bin/arduino-cli"

if ! command -v "$ARDUINO_CLI" >/dev/null 2>&1; then
  ARDUINO_CLI="$(command -v arduino-cli || true)"
fi

if [ -z "$ARDUINO_CLI" ]; then
  echo "ERROR: arduino-cli not found."
  exit 1
fi

PORT="${2:-}"
if [ -z "$PORT" ]; then
  PORT="$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -n 1 || true)"
fi

CHOICE="${1:-}"
if [ -z "$CHOICE" ]; then
  echo "=========================================="
  echo "  MCT443s Team 17 - ESP32 Flasher"
  echo "=========================================="
  echo "  [1] Compile & Upload Main ESP32 (Hiwonder + Encoders + MPU6050)"
  echo "  [2] Compile & Upload ESP32-CAM (OV2640 MJPEG Streamer)"
  echo "  [3] Compile Both Only (no upload)"
  echo "=========================================="
  read -rp "Enter choice [1, 2, or 3]: " CHOICE
fi

case "$CHOICE" in
  1)
    echo "Compiling esp32_motor_driver..."
    "$ARDUINO_CLI" compile --fqbn esp32:esp32:esp32 "$WS_DIR/firmware/esp32_motor_driver"
    if [ -z "$PORT" ]; then
      echo "No serial port (/dev/ttyUSB* or /dev/ttyACM*) found. Connect ESP32 and pass port, e.g. ./flash_esp32.sh 1 /dev/ttyUSB0"
      exit 1
    fi
    echo "Uploading to $PORT..."
    "$ARDUINO_CLI" upload -p "$PORT" --fqbn esp32:esp32:esp32 "$WS_DIR/firmware/esp32_motor_driver"
    ;;
  2)
    echo "Compiling esp32_cam_stream..."
    "$ARDUINO_CLI" compile --fqbn esp32:esp32:esp32cam "$WS_DIR/firmware/esp32_cam_stream"
    if [ -z "$PORT" ]; then
      echo "No serial port (/dev/ttyUSB* or /dev/ttyACM*) found. Connect ESP32-CAM (IO0->GND) and pass port, e.g. ./flash_esp32.sh 2 /dev/ttyUSB0"
      exit 1
    fi
    echo "Uploading to $PORT..."
    "$ARDUINO_CLI" upload -p "$PORT" --fqbn esp32:esp32:esp32cam "$WS_DIR/firmware/esp32_cam_stream"
    ;;
  3)
    "$ARDUINO_CLI" compile --fqbn esp32:esp32:esp32 "$WS_DIR/firmware/esp32_motor_driver"
    "$ARDUINO_CLI" compile --fqbn esp32:esp32:esp32cam "$WS_DIR/firmware/esp32_cam_stream"
    echo "Both ESP32 firmwares compiled successfully!"
    ;;
  *)
    echo "Invalid choice: '$CHOICE'. Please enter 1, 2, or 3."
    exit 1
    ;;
esac
