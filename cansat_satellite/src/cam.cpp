#include <Arduino.h>
#include <SD.h>
#include <SPI.h>
#include <Wire.h>
#include "Module.h"
#include "esp_camera.h"

namespace {

bool sd_ready = false;
int sd_file_index = 1;
SemaphoreHandle_t camera_mutex = nullptr;
SemaphoreHandle_t sd_mutex = nullptr;

}

#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  45
#define SIOD_GPIO_NUM   1
#define SIOC_GPIO_NUM   2
#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    46
#define Y7_GPIO_NUM     8
#define Y6_GPIO_NUM    7
#define Y5_GPIO_NUM     4
#define Y4_GPIO_NUM    41
#define Y3_GPIO_NUM    40
#define Y2_GPIO_NUM    39
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM  42
#define PCLK_GPIO_NUM   5

bool cam_init(bool use_existing_i2c_bus) {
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
  config.pin_sccb_sda = use_existing_i2c_bus ? -1 : SIOD_GPIO_NUM;
  config.pin_sccb_scl = use_existing_i2c_bus ? -1 : SIOC_GPIO_NUM;
  if (use_existing_i2c_bus) config.sccb_i2c_port = Wire1.getBusNum();
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size   = FRAMESIZE_VGA;
  config.fb_count     = 2;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  //  init camera with config data
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("error: cam_init() with 0x%x\n", err);
    return false;
  }
  camera_mutex = xSemaphoreCreateMutex();
  if (camera_mutex == nullptr) {
    Serial.println("Camera mutex creation failed.");
    esp_camera_deinit();
    return false;
  }
  return true;
}

int cam_capture(uint8_t **jpg_buf) {
  if (jpg_buf == nullptr) {
    Serial.println("error: null JPEG buffer pointer (cam_capture)");
    return -1;
  }
  *jpg_buf = nullptr;

  if (camera_mutex == nullptr ||
      xSemaphoreTake(camera_mutex, portMAX_DELAY) != pdTRUE) {
    Serial.println("Camera mutex is unavailable.");
    return -1;
  }

  // Capture RGB565 frame, convert to JPEG, send to the client
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("error: cannot capture (cam_capture)");
    xSemaphoreGive(camera_mutex);
    return -1;
  }  
  Serial.println("Captured");
  //  RGB565 > JPEG (result buf needs to be released)
  size_t jpg_len = 0;
  bool converted = frame2jpg(fb, 80, jpg_buf, &jpg_len);
  esp_camera_fb_return(fb);  //  release fb (MUST)
  xSemaphoreGive(camera_mutex);
  if (!converted || *jpg_buf == nullptr || jpg_len == 0) {
    free(*jpg_buf);
    *jpg_buf = nullptr;
    Serial.println("error: cannot convert to JPEG (cam_capture)");
    return -1;
  }
  Serial.println("Converted to JPEG");
  return static_cast<int>(jpg_len);
}

void cam_release(uint8_t *jpg_buf) {
  //  release JPEG buffer
  free(jpg_buf);
}

bool sd_init() {
  sd_ready = false;
  if (sd_mutex == nullptr) sd_mutex = xSemaphoreCreateMutex();
  if (sd_mutex == nullptr) {
    Serial.println("SD mutex creation failed.");
    return false;
  }
  pinMode(bme_cs, OUTPUT);
  digitalWrite(bme_cs, HIGH);
  pinMode(sd_cs, OUTPUT);
  digitalWrite(sd_cs, HIGH);

  if (!SD.begin(sd_cs, SPI)) {
    Serial.println("SD card mount failed.");
    return false;
  }
  if (SD.cardType() == CARD_NONE) {
    Serial.println("No SD card attached.");
    SD.end();
    return false;
  }

  sd_file_index = 1;
  char path[24];
  while (sd_file_index <= last_sd_file_index) {
    snprintf(path, sizeof(path), "/img_%04d.jpg", sd_file_index);
    if (!SD.exists(path)) break;
    ++sd_file_index;
  }
  if (sd_file_index > last_sd_file_index) {
    Serial.println("No available SD image filename.");
    SD.end();
    return false;
  }

  sd_ready = true;
  Serial.println("SD card ready.");
  return true;
}

bool sd_save_buffer(const uint8_t *buf, size_t len, String &file_name) {
  if (!sd_ready || buf == nullptr || len == 0) {
    Serial.println("SD card is not ready or image data is invalid.");
    return false;
  }
  if (sd_mutex == nullptr ||
      xSemaphoreTake(sd_mutex, portMAX_DELAY) != pdTRUE) {
    Serial.println("SD mutex is unavailable.");
    return false;
  }

  char path[24];
  while (sd_file_index <= last_sd_file_index) {
    snprintf(path, sizeof(path), "/img_%04d.jpg", sd_file_index);
    if (!SD.exists(path)) break;
    ++sd_file_index;
  }
  if (sd_file_index > last_sd_file_index) {
    Serial.println("No available SD image filename.");
    xSemaphoreGive(sd_mutex);
    return false;
  }

  File file = SD.open(path, FILE_WRITE);
  if (!file) {
    Serial.printf("Failed to open %s for writing.\n", path);
    xSemaphoreGive(sd_mutex);
    return false;
  }

  const size_t written = file.write(buf, len);
  file.close();
  if (written != len) {
    SD.remove(path);
    Serial.println("Incomplete SD image write.");
    xSemaphoreGive(sd_mutex);
    return false;
  }

  file_name = path;
  ++sd_file_index;
  Serial.printf("Saved image to %s\n", path);
  xSemaphoreGive(sd_mutex);
  return true;
}

void imu_capture_task(void *pvParameters) {
  IMUCaptureRequest request{};
  for (;;) {
    if (xQueueReceive(imu_capture_queue, &request, portMAX_DELAY) != pdPASS) {
      continue;
    }

    uint8_t *jpg_buf = nullptr;
    const int jpg_len = cam_capture(&jpg_buf);
    String file_name;
    const bool saved = jpg_len > 0 && jpg_buf != nullptr &&
        sd_save_buffer(jpg_buf, static_cast<size_t>(jpg_len), file_name);
    cam_release(jpg_buf);
    if (request.remote_capture) {
      lora_queue_remote_capture_result(
          request.event_id, saved, saved ? file_name.c_str() : nullptr);
      if (!saved) {
        Serial.printf("Remote capture %lu failed.\n",
                      static_cast<unsigned long>(request.event_id));
      }
    } else {
      imu_complete_event_capture(request.event_id, saved,
                                 saved ? file_name.c_str() : nullptr);
      lora_queue_imu_event(imu_event_lora_json(
          request.event_id, request.acceleration, saved,
          saved ? file_name.c_str() : nullptr));
      if (!saved) {
        Serial.printf("IMU event %lu image capture or SD save failed.\n",
                      static_cast<unsigned long>(request.event_id));
      }
    }
  }

}