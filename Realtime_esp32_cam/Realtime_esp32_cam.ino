 #include <Arduino.h>
 #include "esp_camera.h"
 #include "soc/soc.h"
 #include "soc/rtc_cntl_reg.h"
 
 #define CAMERA_MODEL_AI_THINKER
 
 // [BLYNK CONFIG] - Must be at the very top
 #define BLYNK_TEMPLATE_ID "TMPL6jQgLp29x"
 #define BLYNK_TEMPLATE_NAME "Ball Balance System"
 #define BLYNK_AUTH_TOKEN "NiW9Lna43JwPmV_Rq6FEnQM12ZqwAsMa"
 
 #include "camera_pins.h"

 // ================================
 // Types (Moved for Arduino Compatibility)
 // ================================
 typedef struct {
   uint16_t x;
   uint16_t y;
   uint8_t hasBall;
   uint32_t ts_ms;
   uint16_t blob_px;
   uint16_t blob_w;
   uint16_t blob_h;
   uint16_t frame_w;
   uint16_t frame_h;
   uint8_t thr_min8;
 } vision_msg_t;
 
 struct Blob {
   int minX, maxX, minY, maxY;
   int pixelCount;
   int sumX, sumY;
 };
 
 struct RoiState {
   int x0, y0, x1, y1;
   bool valid;
   uint8_t miss;
 };
 
 struct Point {
   int16_t x;
   int16_t y;
 };
 
 // ================================
 // Build-time configuration
 // ================================
 #define ENABLE_WIFI 1
 #define ENABLE_HTTP 0
 #define ENABLE_BLYNK 1
 
 #if ENABLE_WIFI
 #include <WiFi.h>
 #endif
 #if ENABLE_HTTP
 #include <HTTPClient.h>
 #endif
 #if ENABLE_BLYNK
 #include <BlynkSimpleEsp32.h>
 // Auth token defined at top
 
 // [BLYNK LOGIC]
 float g_kp = 0, g_ki = 0, g_kd = 0;
 
 void sendPIDUpdate() {
     char buf[32];
     // Format: P<Kp>,<Ki>,<Kd>\n
     int len = snprintf(buf, sizeof(buf), "P%.2f,%.3f,%.2f\n", g_kp, g_ki, g_kd);
     uartWrite(buf, (size_t)len);
 }
 
 BLYNK_WRITE(V0) { g_kp = param.asFloat(); sendPIDUpdate(); }
 BLYNK_WRITE(V1) { g_ki = param.asFloat(); sendPIDUpdate(); }
 BLYNK_WRITE(V2) { g_kd = param.asFloat(); sendPIDUpdate(); }
 #endif
 
 // WiFi / HTTP (best-effort)
 #define WIFI_SSID "socafe-T3"
 #define WIFI_PASSWORD "soxincamon"
 #define HTTP_SERVER_URL "http://192.168.2.209:5000/upload"
 #define WIFI_RETRY_MS 5000
 #define HTTP_SEND_INTERVAL_MS 100
 #define HTTP_TIMEOUT_MS 200
 #define UART_GUARD_MS 5
 
 // UART config (do NOT use GPIO9/10 on ESP32-CAM)
 #define UART_USE_UART0 1
 #define UART_BAUD 115200
 // Suggested pins for AI Thinker when SD not used: GPIO14/13 or GPIO15/12
 #define UART_TX_PIN 14 // Use Pin GPIO14/13
 #define UART_RX_PIN 13
 #define UART_TX_BUFFER 256
 #define MIRROR_TO_SERIAL_MONITOR 0
 #define SERIAL_MONITOR_BAUD 115200
 
 // Task settings
 #define VISION_TASK_CORE 1
 #define COMM_TASK_CORE 0
 #define VISION_TASK_PRIO 3
 #define COMM_TASK_PRIO 1
 #define VISION_TASK_STACK 8192
 #define COMM_TASK_STACK 4096
 #define FRAME_SIZE FRAMESIZE_QVGA  // FRAMESIZE_QVGA, FRAMESIZE_VGA (or FRAMESIZE_SVGA if PSRAM allows)
 #define VISION_TARGET_FPS_QVGA 45
 #define VISION_TARGET_FPS_VGA 25
 #if (FRAME_SIZE == FRAMESIZE_VGA)
   #define VISION_TARGET_FPS VISION_TARGET_FPS_VGA
 #else
   #define VISION_TARGET_FPS VISION_TARGET_FPS_QVGA
 #endif
 
 // UART output behavior
 #define NO_BALL_SEND_HZ 8
 
 // ROI tracking
 #define ROI_ENABLE 1
 #define ROI_MARGIN 20
 #define ROI_MISS_LIMIT 3
 #define ROI_IMMEDIATE_FALLBACK 0
 
 // Optional smoothing
 #define ENABLE_EMA_FILTER 1
 #define EMA_ALPHA 0.6f
 
 // Detection thresholds (tune for your ball color)
 #define BALL_COLOR_WHITE 1
 #define BALL_COLOR_BLACK 2
 #define BALL_COLOR_COLOR 3
 #define BALL_COLOR_MODE BALL_COLOR_WHITE

 #define WHITE_THR_MIN_8_LOW 140
 #define WHITE_THR_MIN_8_HIGH 210
 #define WHITE_DELTA_5 10

 #define BLACK_THR_MAX_8 60
 #define BLACK_DELTA_5 10

 // For BALL_COLOR_COLOR mode
 #define TARGET_R_MIN 200
 #define TARGET_R_MAX 255
 #define TARGET_G_MIN 200
 #define TARGET_G_MAX 255
 #define TARGET_B_MIN 200
 #define TARGET_B_MAX 255

// For BALL_SIZE
 #define MIN_BALL_SIZE_QVGA 25
 #define MAX_BALL_SIZE_QVGA 3000
 #define MIN_BLOB_WIDTH_QVGA 5
 #define MIN_BLOB_HEIGHT_QVGA 5

 #define MIN_BALL_SIZE_VGA 80
 #define MAX_BALL_SIZE_VGA 8000
 #define MIN_BLOB_WIDTH_VGA 8
 #define MIN_BLOB_HEIGHT_VGA 8

 #define MIN_BALL_SIZE_SVGA 140
 #define MAX_BALL_SIZE_SVGA 10000
 #define MIN_BLOB_WIDTH_SVGA 10
 #define MIN_BLOB_HEIGHT_SVGA 10

 #define FULL_SCAN_STEP_QVGA 2
 #define FULL_SCAN_STEP_VGA 3
 #define FULL_SCAN_STEP_SVGA 4
 #define ROI_SCAN_STEP 1

 #define MIN_CIRCULARITY 0.50f
 #define MAX_ASPECT_RATIO 1.8f
 #define MIN_AREA_RATIO 0.40f

 #define MAX_FLOOD_PIXELS_QVGA 3000
 #define MAX_FLOOD_PIXELS_VGA 9000
 #define MAX_FLOOD_PIXELS_SVGA 9000
 #define FLOOD_STACK_SIZE (MAX_FLOOD_PIXELS_VGA + 64)

 #define LUMA_SAMPLE_GRID_DIV 16

 #define DEBUG_STATUS_HZ 0
 
 // Moved types to top
 
 // ================================
 // Globals
 // ================================
 static QueueHandle_t g_vision_queue = nullptr;
 static uint16_t *g_visited = nullptr;
 static size_t g_visited_len = 0;   // số phần tử (không phải byte)
 static uint16_t g_visit_stamp = 1;
 static uint8_t g_white_thr_min5 = (WHITE_THR_MIN_8_LOW >> 3);
 static uint8_t g_white_delta5 = WHITE_DELTA_5;
 static uint8_t g_scan_phase = 0;

 static int g_min_ball_size = MIN_BALL_SIZE_QVGA;
 static int g_max_ball_size = MAX_BALL_SIZE_QVGA;
 static int g_min_blob_w = MIN_BLOB_WIDTH_QVGA;
 static int g_min_blob_h = MIN_BLOB_HEIGHT_QVGA;
 static int g_full_scan_step = FULL_SCAN_STEP_QVGA;
 static int g_max_flood_pixels = MAX_FLOOD_PIXELS_QVGA;
 
 static int g_frame_w = 0;
 static int g_frame_h = 0;
 static RoiState g_roi = {0, 0, 0, 0, false, 0};
 static bool g_ema_valid = false;
 static float g_ema_x = 0.0f;
 static float g_ema_y = 0.0f;
 static Point g_flood_stack[FLOOD_STACK_SIZE];
 
 #if UART_USE_UART0
   #define DEBUG_BOOT 0
 #else
   #define DEBUG_BOOT 1
 #endif
 #define DEBUG_RUNTIME 0
 
 #if UART_USE_UART0
   #define UART_PORT Serial
 #else
   static HardwareSerial UartSTM(1);
   #define UART_PORT UartSTM
 #endif
 
 #if DEBUG_BOOT
   #define DBG_BEGIN(baud) do { Serial.begin(baud); Serial.setDebugOutput(false); } while (0)
   #define DBG_PRINTLN(x) do { Serial.println(x); } while (0)
   #define DBG_PRINTF(...) do { Serial.printf(__VA_ARGS__); } while (0)
 #else
   #define DBG_BEGIN(baud) do {} while (0)
   #define DBG_PRINTLN(x) do {} while (0)
   #define DBG_PRINTF(...) do {} while (0)
 #endif
 
 // ================================
 // Helpers
 // ================================
 static inline bool isWhitePixel565(uint16_t pixel) {
   const uint8_t r5 = (pixel >> 11) & 0x1F;
   const uint8_t g6 = (pixel >> 5) & 0x3F;
   const uint8_t b5 = pixel & 0x1F;
   const uint8_t g5 = (uint8_t)(g6 >> 1);

   uint8_t min5 = r5;
   if (g5 < min5) min5 = g5;
   if (b5 < min5) min5 = b5;

   uint8_t max5 = r5;
   if (g5 > max5) max5 = g5;
   if (b5 > max5) max5 = b5;

   return (min5 >= g_white_thr_min5) && ((uint8_t)(max5 - min5) <= g_white_delta5);
 }

 static inline bool isBlackPixel565(uint16_t pixel) {
   const uint8_t r5 = (pixel >> 11) & 0x1F;
   const uint8_t g6 = (pixel >> 5) & 0x3F;
   const uint8_t b5 = pixel & 0x1F;
   const uint8_t g5 = (uint8_t)(g6 >> 1);

   uint8_t min5 = r5;
   if (g5 < min5) min5 = g5;
   if (b5 < min5) min5 = b5;

   uint8_t max5 = r5;
   if (g5 > max5) max5 = g5;
   if (b5 > max5) max5 = b5;

   const uint8_t thr_max5 = (BLACK_THR_MAX_8 >> 3);
   return (max5 <= thr_max5) && ((uint8_t)(max5 - min5) <= BLACK_DELTA_5);
 }

 static inline bool isColorPixel565(uint16_t pixel) {
   const uint8_t r5 = (pixel >> 11) & 0x1F;
   const uint8_t g6 = (pixel >> 5) & 0x3F;
   const uint8_t b5 = pixel & 0x1F;

   const uint8_t rMin = (TARGET_R_MIN >> 3);
   const uint8_t rMax = (TARGET_R_MAX >> 3);
   const uint8_t gMin = (TARGET_G_MIN >> 2);
   const uint8_t gMax = (TARGET_G_MAX >> 2);
   const uint8_t bMin = (TARGET_B_MIN >> 3);
   const uint8_t bMax = (TARGET_B_MAX >> 3);

   return (r5 >= rMin && r5 <= rMax &&
           g6 >= gMin && g6 <= gMax &&
           b5 >= bMin && b5 <= bMax);
 }

 static inline bool isColorMatch565(uint16_t pixel) {
 #if (BALL_COLOR_MODE == BALL_COLOR_WHITE)
   return isWhitePixel565(pixel);
 #elif (BALL_COLOR_MODE == BALL_COLOR_BLACK)
   return isBlackPixel565(pixel);
 #else
   return isColorPixel565(pixel);
 #endif
 }

 static uint8_t computeFrameLumaAvg565(const uint16_t *pixels, int width, int height) {
   int step = (width > height ? width : height) / LUMA_SAMPLE_GRID_DIV;
   if (step < 1) step = 1;

   uint32_t sum = 0;
   uint32_t count = 0;
   for (int y = 0; y < height; y += step) {
     const int row = y * width;
     for (int x = 0; x < width; x += step) {
       const uint16_t pixel = pixels[row + x];
       const uint8_t r5 = (pixel >> 11) & 0x1F;
       const uint8_t g6 = (pixel >> 5) & 0x3F;
       const uint8_t b5 = pixel & 0x1F;

       const uint8_t r8 = (uint8_t)(r5 << 3);
       const uint8_t g8 = (uint8_t)(g6 << 2);
       const uint8_t b8 = (uint8_t)(b5 << 3);

       const uint8_t luma = (uint8_t)((r8 * 30 + g8 * 59 + b8 * 11) / 100);
       sum += luma;
       count++;
     }
   }

   if (count == 0) return 128;
   return (uint8_t)(sum / count);
 }

 static void updateAdaptiveWhiteThreshold(const camera_fb_t *fb) {
 #if (BALL_COLOR_MODE == BALL_COLOR_WHITE)
   const uint16_t *pixels = (const uint16_t *)fb->buf;
   const uint8_t luma_avg = computeFrameLumaAvg565(pixels, fb->width, fb->height);
   const int range = WHITE_THR_MIN_8_HIGH - WHITE_THR_MIN_8_LOW;
   int thr_min = WHITE_THR_MIN_8_LOW + ((int)luma_avg * range) / 255;
   if (thr_min < WHITE_THR_MIN_8_LOW) thr_min = WHITE_THR_MIN_8_LOW;
   if (thr_min > WHITE_THR_MIN_8_HIGH) thr_min = WHITE_THR_MIN_8_HIGH;
   g_white_thr_min5 = (uint8_t)(thr_min >> 3);
   g_white_delta5 = WHITE_DELTA_5;
 #else
   (void)fb;
 #endif
 }
 
 static inline float calculateCircularity(const Blob &blob) {
   const int w = blob.maxX - blob.minX + 1;
   const int h = blob.maxY - blob.minY + 1;
   const int area = blob.pixelCount;
   const int perimeter = 2 * (w + h);
   if (perimeter <= 0) return 0.0f;
   return (4.0f * 3.14159f * (float)area) / ((float)perimeter * (float)perimeter);
 }
 
 static inline float calculateAspectRatio(const Blob &blob) {
   const int w = blob.maxX - blob.minX + 1;
   const int h = blob.maxY - blob.minY + 1;
   if (h <= 0) return 999.0f;
   float ratio = (float)w / (float)h;
   return (ratio > 1.0f) ? ratio : (1.0f / ratio);
 }
 
 static inline void uartWrite(const char *buf, size_t len) {
   // Always send to UART_PORT (UART1 for STM32 or UART0 if UART_USE_UART0=1)
   UART_PORT.write((const uint8_t *)buf, len);
 
 #if MIRROR_TO_SERIAL_MONITOR
   // If UART_PORT is UART1, mirror to Serial Monitor (UART0)
   // If UART_USE_UART0=1, UART_PORT is Serial already -> avoid duplicate print
   #if !UART_USE_UART0
     Serial.write((const uint8_t *)buf, len);
   #endif
 #endif
 }
 
 // ================================
 // Camera init
 // ================================
static bool initCamera() {
  camera_config_t config = {};
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
   config.pin_sccb_sda = SIOD_GPIO_NUM;
   config.pin_sccb_scl = SIOC_GPIO_NUM;
   config.pin_d7 = Y9_GPIO_NUM;
   config.pin_d6 = Y8_GPIO_NUM;
   config.pin_d5 = Y7_GPIO_NUM;
   config.pin_d4 = Y6_GPIO_NUM;
   config.pin_d3 = Y5_GPIO_NUM;
   config.pin_d2 = Y4_GPIO_NUM;
   config.pin_d1 = Y3_GPIO_NUM;
   config.pin_d0 = Y2_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAME_SIZE;
  config.jpeg_quality = 12;
  config.fb_count = psramFound() ? 2 : 1;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
 
#if defined(CAMERA_GRAB_LATEST)
  config.grab_mode = CAMERA_GRAB_LATEST;
#else
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
#endif
 
   esp_err_t err = esp_camera_init(&config);
   if (err != ESP_OK) {
     DBG_PRINTF("Camera init failed: 0x%X\n", err);
     return false;
   }
 
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_brightness(s, 0);
    s->set_contrast(s, 1);
    s->set_saturation(s, 0);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 1);
    s->set_gainceiling(s, GAINCEILING_16X);
  }
   return true;
 }
 
 // ================================
 // WiFi / HTTP
 // ================================
 #if ENABLE_WIFI
 static uint32_t g_wifi_last_attempt_ms = 0;
 static bool g_wifi_started = false;
 
 static void wifiStart() {
   if (g_wifi_started) return;
   WiFi.mode(WIFI_STA);
   WiFi.setSleep(false);
   WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
   g_wifi_last_attempt_ms = millis();
   g_wifi_started = true;
   DBG_PRINTLN("WiFi start");
 }
 
 static void wifiMaintain() {
   if (!g_wifi_started) {
     wifiStart();
     return;
   }
 
   if (WiFi.status() == WL_CONNECTED) {
 #if ENABLE_BLYNK
     if (!Blynk.connected()) {
       Blynk.config(BLYNK_AUTH_TOKEN);
     }
 #endif
     return;
   }
 
   const uint32_t now = millis();
   if (now - g_wifi_last_attempt_ms >= WIFI_RETRY_MS) {
     WiFi.disconnect(true);
     WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
     g_wifi_last_attempt_ms = now;
 #if DEBUG_RUNTIME
     DBG_PRINTLN("WiFi reconnect attempt");
 #endif
   }
 }
 #endif
 
 #if ENABLE_HTTP
 static void httpSend(uint16_t x, uint16_t y) {
   if (WiFi.status() != WL_CONNECTED) return;
 
   HTTPClient http;
   http.setTimeout(HTTP_TIMEOUT_MS);
   http.setConnectTimeout(HTTP_TIMEOUT_MS);
   http.begin(HTTP_SERVER_URL);
   http.addHeader("Content-Type", "application/x-www-form-urlencoded");
 
   char payload[32];
   const int len = snprintf(payload, sizeof(payload), "x=%u&y=%u", (unsigned)x, (unsigned)y);
   if (len > 0) {
     http.POST((uint8_t *)payload, (size_t)len);
   }
   http.end();
 }
 #endif
 
 // ================================
 // Vision
 // ================================
static void initVisited(int width, int height) {
  const size_t needed = (size_t)width * (size_t)height; // số pixel
  if (g_visited && g_visited_len == needed) return;
 
   if (g_visited) {
     free(g_visited);
     g_visited = nullptr;
   }
 
   g_visited = (uint16_t *)malloc(needed * sizeof(uint16_t));
   g_visited_len = g_visited ? needed : 0;
 
   g_visit_stamp = 1;
  if (g_visited) {
    memset(g_visited, 0, needed * sizeof(uint16_t));
  }
}

static void updateParamsForFrame(int width, int height) {
  if (width >= 800 || height >= 600) {
    g_min_ball_size = MIN_BALL_SIZE_SVGA;
    g_max_ball_size = MAX_BALL_SIZE_SVGA;
    g_min_blob_w = MIN_BLOB_WIDTH_SVGA;
    g_min_blob_h = MIN_BLOB_HEIGHT_SVGA;
    g_full_scan_step = FULL_SCAN_STEP_SVGA;
    g_max_flood_pixels = MAX_FLOOD_PIXELS_SVGA;
  } else if (width >= 640 || height >= 480) {
    g_min_ball_size = MIN_BALL_SIZE_VGA;
    g_max_ball_size = MAX_BALL_SIZE_VGA;
    g_min_blob_w = MIN_BLOB_WIDTH_VGA;
    g_min_blob_h = MIN_BLOB_HEIGHT_VGA;
    g_full_scan_step = FULL_SCAN_STEP_VGA;
    g_max_flood_pixels = MAX_FLOOD_PIXELS_VGA;
  } else {
    g_min_ball_size = MIN_BALL_SIZE_QVGA;
    g_max_ball_size = MAX_BALL_SIZE_QVGA;
    g_min_blob_w = MIN_BLOB_WIDTH_QVGA;
    g_min_blob_h = MIN_BLOB_HEIGHT_QVGA;
    g_full_scan_step = FULL_SCAN_STEP_QVGA;
    g_max_flood_pixels = MAX_FLOOD_PIXELS_QVGA;
  }
}

 
 static void findBlobFast(const uint16_t *pixels, int width, int height,
                          int startX, int startY, Blob *blob) {
   int stackTop = 0;
   blob->minX = blob->maxX = startX;
   blob->minY = blob->maxY = startY;
   blob->pixelCount = 0;
   blob->sumX = 0;
   blob->sumY = 0;
 
   g_flood_stack[stackTop++] = {(int16_t)startX, (int16_t)startY};
 
   while (stackTop > 0) {
     const Point p = g_flood_stack[--stackTop];
     const int x = p.x;
     const int y = p.y;
 
     if ((unsigned)x >= (unsigned)width || (unsigned)y >= (unsigned)height) continue;
 
     const int idx = y * width + x;
     if (g_visited[idx] == g_visit_stamp) continue;
 
     const uint16_t pixel = pixels[idx];
     if (!isColorMatch565(pixel)) continue;
 
     g_visited[idx] = g_visit_stamp;
     blob->pixelCount++;
     if (blob->pixelCount > g_max_flood_pixels) {
      blob->pixelCount = 0;
      return;
    }
 
     blob->sumX += x;
     blob->sumY += y;
 
     if (x < blob->minX) blob->minX = x;
     else if (x > blob->maxX) blob->maxX = x;
     if (y < blob->minY) blob->minY = y;
     else if (y > blob->maxY) blob->maxY = y;
 
    if (stackTop + 4 > FLOOD_STACK_SIZE) { blob->pixelCount=0; return; }
 
 g_flood_stack[stackTop++] = {(int16_t)(x + 1), (int16_t)y};
 g_flood_stack[stackTop++] = {(int16_t)(x - 1), (int16_t)y};
 g_flood_stack[stackTop++] = {(int16_t)x, (int16_t)(y + 1)};
 g_flood_stack[stackTop++] = {(int16_t)x, (int16_t)(y - 1)};
 
   }
 }
 
static bool scanRegion(const camera_fb_t *fb, int x0, int y0, int x1, int y1, int step, int offset, Blob *best) {
  const int width = fb->width;
  const int height = fb->height;
  const uint16_t *pixels = (const uint16_t *)fb->buf;

  if (step < 1) step = 1;
  if (offset < 0) offset = 0;
  if (offset >= step) offset = offset % step;

  int y_start = y0 + offset;
  if (y_start > y1) y_start = y0;

  for (int y = y_start; y <= y1; y += step) {
    const int row = y * width;
    int x_start = x0 + offset;
    if (x_start > x1) x_start = x0;

    for (int x = x_start; x <= x1; x += step) {
      const int idx = row + x;
      if (g_visited[idx] == g_visit_stamp) continue;
 
       const uint16_t pixel = pixels[idx];
       if (!isColorMatch565(pixel)) continue;
 
      Blob blob;
      findBlobFast(pixels, width, height, x, y, &blob);
      if (blob.pixelCount < g_min_ball_size || blob.pixelCount > g_max_ball_size) continue;

      const int bw = blob.maxX - blob.minX + 1;
      const int bh = blob.maxY - blob.minY + 1;
      if (bw < g_min_blob_w || bh < g_min_blob_h) continue;
 
       const float areaRatio = (float)blob.pixelCount / (float)(bw * bh);
       if (areaRatio < MIN_AREA_RATIO) continue;
 
       const float circularity = calculateCircularity(blob);
       const float aspectRatio = calculateAspectRatio(blob);
       if (circularity < MIN_CIRCULARITY || aspectRatio > MAX_ASPECT_RATIO) continue;
 
       if (blob.pixelCount > best->pixelCount) {
         *best = blob;
       }
     }
 
     if ((y & 0x0F) == 0) {
       taskYIELD();
     }
   }
 
  return best->pixelCount >= g_min_ball_size;
 }
 
static bool detectBall(const camera_fb_t *fb, uint16_t *outX, uint16_t *outY, Blob *outBlob) {
  if (!fb || fb->format != PIXFORMAT_RGB565) return false;
 
  if (g_frame_w != fb->width || g_frame_h != fb->height) {
    g_frame_w = fb->width;
    g_frame_h = fb->height;
    initVisited(g_frame_w, g_frame_h);
    updateParamsForFrame(g_frame_w, g_frame_h);
    g_roi.valid = false;
    g_ema_valid = false;
    g_scan_phase = 0;
  }

 if (!g_visited || g_visited_len == 0) return false;

 g_visit_stamp++;
 if (g_visit_stamp == 0) { 
   // overflow wrap về 0 -> reset toàn bộ để tránh nhầm visited
   memset(g_visited, 0, g_visited_len * sizeof(uint16_t));
   g_visit_stamp = 1;
 }
 
  updateAdaptiveWhiteThreshold(fb);

  Blob best;
  best.pixelCount = 0;
 
   const int w = fb->width;
   const int h = fb->height;
 
  bool found = false;
  int coarse_step = g_full_scan_step;
  if (coarse_step < 1) coarse_step = 1;

#if ROI_ENABLE
  if (g_roi.valid) {
    found = scanRegion(fb, g_roi.x0, g_roi.y0, g_roi.x1, g_roi.y1, ROI_SCAN_STEP, 0, &best);
  }
#endif

  if (!found) {
    int offset = (coarse_step > 1) ? g_scan_phase : 0;
    if (coarse_step > 1) {
      g_scan_phase++;
      if (g_scan_phase >= (uint8_t)coarse_step) g_scan_phase = 0;
    }
    found = scanRegion(fb, 0, 0, w - 1, h - 1, coarse_step, offset, &best);
  }

  if (found && coarse_step > 1) {
    int rx0 = best.minX - ROI_MARGIN;
    int ry0 = best.minY - ROI_MARGIN;
    int rx1 = best.maxX + ROI_MARGIN;
    int ry1 = best.maxY + ROI_MARGIN;
    if (rx0 < 0) rx0 = 0;
    if (ry0 < 0) ry0 = 0;
    if (rx1 >= w) rx1 = w - 1;
    if (ry1 >= h) ry1 = h - 1;

    g_visit_stamp++;
    if (g_visit_stamp == 0) {
      memset(g_visited, 0, g_visited_len * sizeof(uint16_t));
      g_visit_stamp = 1;
    }

    Blob refined;
    refined.pixelCount = 0;
    if (scanRegion(fb, rx0, ry0, rx1, ry1, ROI_SCAN_STEP, 0, &refined)) {
      if (refined.pixelCount >= g_min_ball_size) {
        best = refined;
      }
    }
  }

  if (found) {
     uint16_t cx = (uint16_t)(best.sumX / best.pixelCount);
     uint16_t cy = (uint16_t)(best.sumY / best.pixelCount);
 
 #if ENABLE_EMA_FILTER
     if (!g_ema_valid) {
       g_ema_x = (float)cx;
       g_ema_y = (float)cy;
       g_ema_valid = true;
     } else {
       g_ema_x = (EMA_ALPHA * (float)cx) + ((1.0f - EMA_ALPHA) * g_ema_x);
       g_ema_y = (EMA_ALPHA * (float)cy) + ((1.0f - EMA_ALPHA) * g_ema_y);
     }
     cx = (uint16_t)(g_ema_x + 0.5f);
     cy = (uint16_t)(g_ema_y + 0.5f);
 #endif
 
    *outX = cx;
    *outY = cy;
    if (outBlob) {
      *outBlob = best;
    }
 
 #if ROI_ENABLE
     int x0 = best.minX - ROI_MARGIN;
     int y0 = best.minY - ROI_MARGIN;
     int x1 = best.maxX + ROI_MARGIN;
     int y1 = best.maxY + ROI_MARGIN;
     if (x0 < 0) x0 = 0;
     if (y0 < 0) y0 = 0;
     if (x1 >= w) x1 = w - 1;
     if (y1 >= h) y1 = h - 1;
     g_roi.x0 = x0;
     g_roi.y0 = y0;
     g_roi.x1 = x1;
     g_roi.y1 = y1;
     g_roi.valid = true;
     g_roi.miss = 0;
 #endif
     return true;
   }
 
 #if ROI_ENABLE
   if (g_roi.valid) {
     g_roi.miss++;
     if (g_roi.miss >= ROI_MISS_LIMIT) {
       g_roi.valid = false;
     }
   }
 #endif
 
  g_ema_valid = false;
  if (outBlob) {
    outBlob->pixelCount = 0;
    outBlob->minX = 0;
    outBlob->maxX = 0;
    outBlob->minY = 0;
    outBlob->maxY = 0;
    outBlob->sumX = 0;
    outBlob->sumY = 0;
  }
  return false;
}
 
 // ================================
 // Tasks
 // ================================
 static void TaskVision(void *pv) {
   const TickType_t period = (VISION_TARGET_FPS > 0) ? pdMS_TO_TICKS(1000 / VISION_TARGET_FPS) : 0;
   TickType_t lastWake = xTaskGetTickCount();
 
   for (;;) {
     camera_fb_t *fb = esp_camera_fb_get();
     if (!fb) {
       vTaskDelay(pdMS_TO_TICKS(1));
       continue;
     }
 
    vision_msg_t msg;
    msg.ts_ms = millis();
    msg.x = 0;
    msg.y = 0;
    msg.hasBall = 0;
    msg.blob_px = 0;
    msg.blob_w = 0;
    msg.blob_h = 0;
    msg.frame_w = (uint16_t)fb->width;
    msg.frame_h = (uint16_t)fb->height;

    uint16_t cx = 0, cy = 0;
    Blob best;
    best.pixelCount = 0;
    if (detectBall(fb, &cx, &cy, &best)) {
      msg.x = cx;
      msg.y = cy;
      msg.hasBall = 1;
      msg.blob_px = (uint16_t)best.pixelCount;
      msg.blob_w = (uint16_t)(best.maxX - best.minX + 1);
      msg.blob_h = (uint16_t)(best.maxY - best.minY + 1);
    }
    msg.thr_min8 = (uint8_t)(g_white_thr_min5 << 3);
 
     xQueueOverwrite(g_vision_queue, &msg);
     esp_camera_fb_return(fb);
 
     if (period > 0) {
       vTaskDelayUntil(&lastWake, period);
     } else {
       taskYIELD();
     }
   }
 }
 
static void TaskComm(void *pv) {
  vision_msg_t msg;
  vision_msg_t last_msg = {0, 0, 0, 0};
  uint32_t last_no_ball_ms = 0;
  uint32_t last_uart_ms = 0;
  uint32_t last_http_ms = 0;
  uint32_t last_debug_ms = 0;
 
   for (;;) {
     const bool got = (xQueueReceive(g_vision_queue, &msg, pdMS_TO_TICKS(2)) == pdTRUE);
    if (got) {
      last_msg = msg;
    }
 
     const uint32_t now = millis();
 
     if (got) {
       if (msg.hasBall) {
         char buf[24];
         const int len = snprintf(buf, sizeof(buf), "B%u,%u\n", (unsigned)msg.x, (unsigned)msg.y);
         if (len > 0) {
           uartWrite(buf, (size_t)len);
           last_uart_ms = now;
         }
       } else {
 #if NO_BALL_SEND_HZ > 0
         const uint32_t min_period = 1000 / NO_BALL_SEND_HZ;
         if (now - last_no_ball_ms >= min_period) {
           const char *n = "N\n";
           uartWrite(n, 2);
           last_no_ball_ms = now;
           last_uart_ms = now;
         }
 #endif
       }
     } else {
 #if NO_BALL_SEND_HZ > 0
       if (!last_msg.hasBall) {
         const uint32_t min_period = 1000 / NO_BALL_SEND_HZ;
         if (now - last_no_ball_ms >= min_period) {
           const char *n = "N\n";
           uartWrite(n, 2);
           last_no_ball_ms = now;
           last_uart_ms = now;
         }
       }
 #endif
     }
 
 #if ENABLE_WIFI
     wifiMaintain();
 #endif
 
 #if ENABLE_BLYNK
     Blynk.run();
     
     // [BLYNK TELEMETRY] Send Ball Position every 200ms
     static uint32_t last_blynk_send = 0;
     if (now - last_blynk_send > 200) {
        if (last_msg.hasBall) {
            Blynk.virtualWrite(V3, last_msg.x);
            Blynk.virtualWrite(V4, last_msg.y);
        } else {
            // Optional: Send 0 or keep last value
            Blynk.virtualWrite(V3, 0); 
            Blynk.virtualWrite(V4, 0);
        }
        last_blynk_send = now;
     }
 #endif
 
 #if ENABLE_HTTP
     if (last_msg.hasBall && (now - last_http_ms >= HTTP_SEND_INTERVAL_MS)) {
       if (now - last_uart_ms >= UART_GUARD_MS) {
         httpSend(last_msg.x, last_msg.y);
         last_http_ms = now;
       }
     }
 #endif
 
#if (DEBUG_STATUS_HZ > 0) && !UART_USE_UART0
    const uint32_t debug_period = 1000 / DEBUG_STATUS_HZ;
    if (now - last_debug_ms >= debug_period) {
      Serial.printf("DBG f=%ux%u thr=%u px=%u bw=%u bh=%u %c\n",
                    (unsigned)last_msg.frame_w,
                    (unsigned)last_msg.frame_h,
                    (unsigned)last_msg.thr_min8,
                    (unsigned)last_msg.blob_px,
                    (unsigned)last_msg.blob_w,
                    (unsigned)last_msg.blob_h,
                    last_msg.hasBall ? 'B' : 'N');
      last_debug_ms = now;
    }
#endif

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
 
// ================================
// Setup / Loop
// ================================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
 
  // Initialize Serial for debug output
  // Always initialize Serial for debugging, regardless of MIRROR_TO_SERIAL_MONITOR
  Serial.begin(SERIAL_MONITOR_BAUD);
  Serial.setDebugOutput(false);
  delay(2000);  // Wait for ESP32 to boot and Serial to be ready
  
  // Flush any garbage data
  Serial.flush();
  delay(100);
  
  DBG_PRINTLN("========================================");
  DBG_PRINTLN("ESP32-CAM Ball Detection v2.0 Realtime");
  DBG_PRINTLN("========================================");
  DBG_PRINTLN("Starting initialization...");
 
   if (!initCamera()) {
     DBG_PRINTLN("FATAL: Camera init failed");
     DBG_PRINTLN("System will halt. Check power and camera connection.");
     while (true) {
       delay(1000);  // Use delay instead of vTaskDelay in setup
       DBG_PRINTLN("Waiting...");
     }
   }
   DBG_PRINTLN("Camera OK");
 
   DBG_PRINTLN("Initializing UART...");
   UART_PORT.setTxBufferSize(UART_TX_BUFFER);
   #if UART_USE_UART0
     UART_PORT.begin(UART_BAUD); // Default pins (GPIO 1/3)
   #else
     UART_PORT.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
   #endif
   delay(100);  // Wait for UART to initialize
   DBG_PRINTLN("UART OK");
 
 #if ENABLE_WIFI
   DBG_PRINTLN("Starting WiFi...");
   // wifiStart(); // BLYNK handles WiFi internally if we use Blynk.begin
   // But we keep manual wifi for non-blynk mode.
   
   #if ENABLE_BLYNK
     Blynk.begin(BLYNK_AUTH_TOKEN, WIFI_SSID, WIFI_PASSWORD);
     DBG_PRINTLN("Blynk connected");
   #else
     wifiStart();
   #endif
   DBG_PRINTLN("WiFi start requested");
 #endif
 
   DBG_PRINTLN("Creating vision queue...");
   g_vision_queue = xQueueCreate(1, sizeof(vision_msg_t));
   if (!g_vision_queue) {
     DBG_PRINTLN("FATAL: Queue alloc failed");
     while (true) {
       delay(1000);
       DBG_PRINTLN("Waiting...");
     }
   }
   DBG_PRINTLN("Queue created OK");
 
   DBG_PRINTLN("Creating tasks...");
   xTaskCreatePinnedToCore(TaskVision, "TaskVision", VISION_TASK_STACK, nullptr, VISION_TASK_PRIO, nullptr, VISION_TASK_CORE);
   xTaskCreatePinnedToCore(TaskComm, "TaskComm", COMM_TASK_STACK, nullptr, COMM_TASK_PRIO, nullptr, COMM_TASK_CORE);
   delay(100);  // Give tasks time to start
 
   DBG_PRINTLN("========================================");
   DBG_PRINTLN("System ready - Starting detection...");
   DBG_PRINTLN("========================================");
 }
 
 void loop() {
   vTaskDelay(pdMS_TO_TICKS(1000));
 }
 
