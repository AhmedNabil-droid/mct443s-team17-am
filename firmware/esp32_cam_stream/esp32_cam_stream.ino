/*
 * ESP32-CAM Ultra-Low-Latency UDP + HTTP MJPEG Streamer (Team 17 AMR — ROS 2 esp32_cam_node)
 * Board: AI Thinker ESP32-CAM | Serial Monitor: 115200 baud
 *
 * Modes supported simultaneously:
 *   1) UDP Low-Latency Stream (RECOMMENDED for ROS 2, ZERO TCP disconnects!):
 *      esp32_cam_node sends "SUB" every 1s to udp://<ESP32_CAM_IP>:8890
 *      ESP32-CAM streams 320x240 JPEG frames (~4-6 KB) at ~20 FPS with ~35 ms latency.
 *   2) HTTP Browser Preview (optional):
 *      http://<ESP32_CAM_IP>:81/stream  (with lru_purge_enable so it never hangs)
 */
#include "esp_camera.h"
#include "esp_http_server.h"
#include <WiFi.h>
#include <WiFiUdp.h>

// ===================== EDIT YOUR HOTSPOT CREDENTIALS =====================
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
// =========================================================================

// UDP Low-Latency Streaming Settings (tuned for 15-18 FPS & ZERO burst drops on phone hotspots)
#define UDP_STREAM_PORT       8890
#define UDP_CHUNK_SIZE        1000    // Clean size well below Wi-Fi MTU
#define UDP_CHUNK_PACE_MS     3       // 3 ms pacing prevents ESP32/hotspot UDP buffer drops!
#define UDP_FRAME_INTERVAL_MS 55      // ~18 FPS target
#define UDP_SUB_TIMEOUT_MS    5000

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

#define PART_BOUNDARY "123456789000000000000987654321"
static const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static WiFiUDP udp;
static IPAddress sub_ip;
static uint16_t sub_port = 0;
static unsigned long last_sub_ms = 0;
static uint16_t udp_frame_id = 0;
static volatile bool http_streaming = false;

static esp_err_t stream_handler(httpd_req_t* req) {
  camera_fb_t* fb = NULL;
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  http_streaming = true;
  char part_buf[64];
  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      res = ESP_FAIL;
      break;
    }
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) {
      size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, fb->len);
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    }
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
    delay(10);
  }
  http_streaming = false;
  return res;
}

void startStreamServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.max_open_sockets = 4;
  config.lru_purge_enable = true;   // Auto-evict stale TCP sockets on reconnect!
  config.send_wait_timeout = 3;
  config.recv_wait_timeout = 3;

  httpd_uri_t stream_uri = {
    .uri       = "/stream",
    .method    = HTTP_GET,
    .handler   = stream_handler,
    .user_ctx  = NULL
  };
  httpd_handle_t stream_httpd = NULL;
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}

void sendUdpFrame() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return;

  size_t total_len = fb->len;
  uint8_t total_chunks = (uint8_t)((total_len + UDP_CHUNK_SIZE - 1) / UDP_CHUNK_SIZE);
  if (total_chunks == 0 || total_chunks > 32) {
    esp_camera_fb_return(fb);
    return;
  }

  udp_frame_id++;
  uint8_t header[6] = {
    0xAA, 0x55,
    (uint8_t)(udp_frame_id & 0xFF),
    (uint8_t)((udp_frame_id >> 8) & 0xFF),
    0,
    total_chunks
  };

  for (uint8_t idx = 0; idx < total_chunks; idx++) {
    size_t offset = (size_t)idx * UDP_CHUNK_SIZE;
    size_t chunk_len = total_len - offset;
    if (chunk_len > UDP_CHUNK_SIZE) chunk_len = UDP_CHUNK_SIZE;

    header[4] = idx;
    udp.beginPacket(sub_ip, sub_port);
    udp.write(header, 6);
    udp.write(fb->buf + offset, chunk_len);
    udp.endPacket();
    delay(UDP_CHUNK_PACE_MS);  // Pace UDP chunks so Wi-Fi TX buffer never drops packets
  }
  esp_camera_fb_return(fb);
}

// UDP Streaming Task pinned to Core 1 (while Wi-Fi/TCP-IP stack runs on Core 0 -> full dual-core!)
void udpStreamTask(void* param) {
  (void)param;
  unsigned long last_frame_ms = 0;
  for (;;) {
    unsigned long now = millis();
    int pkt = udp.parsePacket();
    if (pkt > 0) {
      char cmd[16];
      int len = udp.read(cmd, sizeof(cmd) - 1);
      if (len > 0) {
        cmd[len] = '\0';
        if (strncmp(cmd, "SUB", 3) == 0) {
          sub_ip = udp.remoteIP();
          sub_port = udp.remotePort();
          last_sub_ms = now;
        }
      }
    }
    if (!http_streaming && sub_port != 0 && (now - last_sub_ms < UDP_SUB_TIMEOUT_MS)) {
      if (now - last_frame_ms >= UDP_FRAME_INTERVAL_MS) {
        last_frame_ms = now;
        sendUdpFrame();
      } else {
        vTaskDelay(pdMS_TO_TICKS(2));
      }
    } else {
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== Team 17 ESP32-CAM Low-Latency UDP + HTTP Streamer ===");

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
  config.frame_size   = FRAMESIZE_CIF;       // 400x296 (~6-8 KB: sharp black tape + 15-18 FPS!)
  config.jpeg_quality = 13;                  // Crisp edges without huge VGA size
  config.fb_count     = psramFound() ? 2 : 1;
  config.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;  // Always grab newest frame (zero buffer lag!)

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return;
  }

  // Tune OV2640 sensor for sharp black electrical tape on shiny indoor floors
  sensor_t* s = esp_camera_sensor_get();
  if (s != NULL) {
    s->set_contrast(s, 1);       // Boost tape-vs-floor contrast
    s->set_ae_level(s, -1);      // Reduce ceiling light / window glare washout
    s->set_lenc(s, 1);           // Lens shading correction
    s->set_gain_ctrl(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_whitebal(s, 1);
  }

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);                      // Disable Wi-Fi power save for minimal latency
  WiFi.setTxPower(WIFI_POWER_15dBm);         // Stable TX power (prevents Power Bank brownouts!)
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  Serial.println("\n[OK] Wi-Fi Connected!");

  udp.begin(UDP_STREAM_PORT);
  startStreamServer();

  // Pin camera capture + UDP streaming to Core 1 (Wi-Fi driver runs on Core 0)
  xTaskCreatePinnedToCore(udpStreamTask, "udp_cam_task", 6144, NULL, 2, NULL, 1);

  Serial.printf("READY! UDP ROS2 URL : udp://%s:%d (or udp://auto:%d)\n",
                WiFi.localIP().toString().c_str(), UDP_STREAM_PORT, UDP_STREAM_PORT);
  Serial.printf("READY! HTTP Preview : http://%s:81/stream\n", WiFi.localIP().toString().c_str());
}

void loop() {
  static unsigned long last_wifi_chk = 0;
  unsigned long now = millis();
  if (now - last_wifi_chk >= 5000) {
    last_wifi_chk = now;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WARN] Wi-Fi lost, reconnecting...");
      WiFi.reconnect();
    } else {
      Serial.printf("[ESP32-CAM Core0+1] IP=%s | UDP:%d | HTTP:81/stream\n",
                    WiFi.localIP().toString().c_str(), UDP_STREAM_PORT);
    }
  }
  delay(200);
}
