#include "esp_camera.h"

// Default pinout: ESP32-S3-CAM dual-USB-C boards (ESP32S3_EYE / Freenove / Goouuu N16R8)
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5

#define Y2_GPIO_NUM    11
#define Y3_GPIO_NUM    9
#define Y4_GPIO_NUM    8
#define Y5_GPIO_NUM    10
#define Y6_GPIO_NUM    12
#define Y7_GPIO_NUM    18
#define Y8_GPIO_NUM    17
#define Y9_GPIO_NUM    16
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

// Serial0 always maps to UART0 (the USB-UART bridge port), even if USB CDC On Boot is enabled.
#define CAM_SERIAL Serial0
// Default 2,000,000 baud for reliable USB-UART streaming (40 MHz XTAL / 10 = 4,000,000 if clean).
static const uint32_t BAUD_RATE = 2000000;

static const uint8_t FRAME_HEADER[4] = {0xAA, 0x55, 0xCA, 0xFE};
static const uint8_t FRAME_FOOTER[4] = {0x55, 0xAA, 0xEF, 0xBE};

static bool cam_ready = false;
static esp_err_t cam_init_err = ESP_OK;

void setup() {
  CAM_SERIAL.setDebugOutput(false);
  // 32 KB TX ring buffer lets UART ISR transmit a frame in background while next frame captures.
  CAM_SERIAL.setTxBufferSize(32768);
  CAM_SERIAL.begin(BAUD_RATE);
  delay(200);

  camera_config_t config = {};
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
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.jpeg_quality = 15;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;  // 640x480
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count = 3;
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size = FRAMESIZE_QVGA;  // 320x240 fallback if PSRAM is disabled
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  cam_init_err = esp_camera_init(&config);
  if (cam_init_err != ESP_OK) {
    CAM_SERIAL.printf("\nCAM_INIT_ERR:0x%x\n", cam_init_err);
    return;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr) {
    s->set_vflip(s, 1);
    s->set_aec2(s, 1);
    s->set_lenc(s, 1);
    s->set_bpc(s, 1);
    s->set_wpc(s, 1);
    if (s->id.PID == OV3660_PID) {
      s->set_brightness(s, 1);
      s->set_saturation(s, -2);
    }
  }
  cam_ready = true;
}

void loop() {
  if (!cam_ready) {
    CAM_SERIAL.printf("CAM_INIT_ERR:0x%x\n", cam_init_err);
    delay(2000);
    return;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    delay(2);
    return;
  }

  // Only transmit valid JPEG frames (starts with JPEG SOI 0xFF 0xD8).
  if (fb->format == PIXFORMAT_JPEG && fb->len >= 2 && fb->buf[0] == 0xFF && fb->buf[1] == 0xD8) {
    uint32_t len = (uint32_t)fb->len;
    uint8_t header[8] = {
      FRAME_HEADER[0], FRAME_HEADER[1], FRAME_HEADER[2], FRAME_HEADER[3],
      (uint8_t)(len & 0xFF),
      (uint8_t)((len >> 8) & 0xFF),
      (uint8_t)((len >> 16) & 0xFF),
      (uint8_t)((len >> 24) & 0xFF),
    };
    CAM_SERIAL.write(header, sizeof(header));
    CAM_SERIAL.write(fb->buf, len);
    CAM_SERIAL.write(FRAME_FOOTER, sizeof(FRAME_FOOTER));
  }

  esp_camera_fb_return(fb);
}
