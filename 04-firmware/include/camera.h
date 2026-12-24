#pragma once
#include "config.h"
#include <esp_camera.h>
static bool cameraBegin() {
  camera_config_t c = {}; c.ledc_channel = LEDC_CHANNEL_7; c.ledc_timer = LEDC_TIMER_3; c.pin_d0 = CAM_D2; c.pin_d1 = CAM_D3; c.pin_d2 = CAM_D4; c.pin_d3 = CAM_D5; c.pin_d4 = CAM_D6; c.pin_d5 = CAM_D7; c.pin_d6 = CAM_D8; c.pin_d7 = CAM_D9;
  c.pin_xclk = CAM_XCLK; c.pin_pclk = CAM_PCLK; c.pin_vsync = CAM_VSYNC; c.pin_href = CAM_HREF; c.pin_sccb_sda = CAM_SDA; c.pin_sccb_scl = CAM_SCL; c.pin_pwdn = -1; c.pin_reset = -1;
  c.xclk_freq_hz = 20000000; c.pixel_format = PIXFORMAT_JPEG; c.frame_size = FRAMESIZE_VGA; c.jpeg_quality = 12; c.fb_count = 2; c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  return esp_camera_init(&c) == ESP_OK;
}
