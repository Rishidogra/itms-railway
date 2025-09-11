#include "esp_camera.h"
#include <WiFi.h>
#include <HTTPClient.h>

// WiFi credentials
const char* ssid = "Kanishak";
const char* password = "kanishakm7526";

// Flask server endpoints
String serverName = "http://10.12.249.123:5001/upload";
String logServer  = "http://10.12.249.123:5001/log";

// CAMERA_MODEL_AI_THINKER pin definitions (EXACTLY like default example)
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

void sendLog(String msg) {
  Serial.println(msg);
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.begin(logServer);
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    String httpRequestData = "log=" + msg;
    http.POST(httpRequestData);
    http.end();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  // Camera configuration (COPIED from working example pattern)
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  // Frame size and quality settings (like default example)
  if(psramFound()){
    config.frame_size = FRAMESIZE_UXGA;
    config.jpeg_quality = 10;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
  }

  // Camera init (EXACTLY like default example)
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);
    sendLog("Camera init failed with error 0x" + String(err, HEX));
    return;
  }

  // Get sensor and apply settings (like default example)
  sensor_t * s = esp_camera_sensor_get();
  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1); // flip it back
    s->set_brightness(s, 1); // up the brightness just a bit
    s->set_saturation(s, -2); // lower the saturation
  }
  
  // Set lower frame size for streaming stability
  s->set_framesize(s, FRAMESIZE_QVGA);

  sendLog("✅ Camera initialized successfully!");

  // Connect to WiFi
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("");
  Serial.println("WiFi connected");
  sendLog("✅ WiFi connected");
  
  Serial.print("Camera Ready! Go to: http://");
  Serial.print(WiFi.localIP());
  sendLog("Camera ready for streaming");
}

void loop() {
  // Only capture if WiFi is connected
  if (WiFi.status() != WL_CONNECTED) {
    sendLog("WiFi disconnected, reconnecting...");
    WiFi.reconnect();
    delay(1000);
    return;
  }

  // Capture frame
  camera_fb_t * fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture failed");
    sendLog("❌ Camera capture failed");
    delay(1000);
    return;
  }

  // Send to Flask server
  HTTPClient http;
  http.begin(serverName);
  http.addHeader("Content-Type", "image/jpeg");
  
  int httpResponseCode = http.POST(fb->buf, fb->len);
  
  if (httpResponseCode > 0) {
    Serial.printf("✅ Frame sent successfully: %d\n", httpResponseCode);
    sendLog("✅ Frame sent: " + String(httpResponseCode) + " (size: " + String(fb->len) + " bytes)");
  } else {
    Serial.printf("❌ HTTP POST failed: %d\n", httpResponseCode);
    sendLog("❌ Send failed: " + String(httpResponseCode));
  }
  
  http.end();
  esp_camera_fb_return(fb);
  
  // Reasonable delay for streaming
  delay(1000); // 1 FPS
}
