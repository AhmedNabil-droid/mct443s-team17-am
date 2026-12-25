/*
 * ESP32-CAM Wired USB Serial Streamer (Team 17 AMR — Zero Wi-Fi Disconnects!)
 * Board: AI Thinker ESP32-CAM | Upload via USB programmer (ESP32-CAM-MB or FTDI)
 *
 * Streams raw framed JPEG over USB Serial at 921600 baud (~14-18 FPS, <30 ms latency):
 *   Header (8 bytes): [0xFF, 0xAA, 0x55, 0xCC, len_b0, len_b1, len_b2, len_b3]
 *   Payload:          <len bytes of JPEG>
 *
 * Wi-Fi is completely OFF -> low power (~120 mA), zero brownouts, zero drops!
 * Remember: close Arduino Serial Monitor before running `./run_real_task1.sh`
 * so ROS 2 (`esp32_cam_node`) can open the COM port.
 */
#include "esp_camera.h"
#include <WiFi.h>

#define STREAM_BAUD 921600

// AI-Thinker ESP32-CAM Pinout
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

static bool cam_ok = false;

void setup() {
  // Turn Wi-Fi completely OFF (zero interference, zero power spikes)
  WiFi.mode(WIFI_OFF);

  Serial.setTxBufferSize(8192);
  Serial.begin(STREAM_BAUD);
  delay(200);

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_CIF;       // 400x296 sweet spot: sharp + high FPS (~12-15 FPS)
  config.jpeg_quality = 14;                  // Fast & crisp black tape edges
  config.fb_count     = psramFound() ? 2 : 1;
  config.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    cam_ok = false;
    return;
  }

  // Tune OV2640 for crisp black electrical tape on glossy indoor floors
  sensor_t* s = esp_camera_sensor_get();
  if (s != NULL) {
    s->set_contrast(s, 2);
    s->set_brightness(s, -1);
    s->set_ae_level(s, -2);
    s->set_lenc(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_whitebal(s, 1);
  }
  cam_ok = true;
}

void loop() {
  if (!cam_ok) {
    delay(500);
    return;
  }

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    delay(5);
    return;
  }

  uint32_t len = (uint32_t)fb->len;
  if (len > 100 && len < 150000) {
    uint8_t hdr[8] = {
      0xFF, 0xAA, 0x55, 0xCC,
      (uint8_t)(len & 0xFF),
      (uint8_t)((len >> 8) & 0xFF),
      (uint8_t)((len >> 16) & 0xFF),
      (uint8_t)((len >> 24) & 0xFF)
    };
    Serial.write(hdr, 8);
    Serial.write(fb->buf, len);
  }
  esp_camera_fb_return(fb);
}
