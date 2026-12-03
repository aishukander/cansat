#ifndef MODULE_H
#define MODULE_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "secrets.h"

const uint8_t bme_cs = D7;
const uint8_t sd_cs = D6;
const uint8_t light_sensor = A4;
const uint8_t board_led = D13;
const uint8_t lora_rx = RX;
const uint8_t lora_tx = TX;
// GPS module TX connects to gps_rx; GPS module RX connects to gps_tx.
const uint8_t gps_rx = D3;
const uint8_t gps_tx = D14;
const uint8_t lora_m0 = D10;
const uint8_t lora_m1 = D11;
constexpr uint8_t lora_address_high = 0x00;
constexpr uint8_t lora_group = 0x01;
constexpr uint8_t lora_channel = 0x01;

constexpr uint32_t wifi_connect_timeout_ms = 20000;
constexpr float imu_acceleration_limit_m_s2 = 4.0f;
constexpr uint32_t imu_capture_interval_ms = 10000;
constexpr uint32_t imu_activity_timeout_ms = 500;

const uint8_t web_port = 80;
const int last_sd_file_index = 9999;

struct SensorData {
  float hpa;
  float temp;
  float humi;
};

struct GPSData {
  bool valid;
  double latitude;
  double longitude;
  double altitude;
  uint8_t satellites_in_view;
  uint8_t satellites_used;
  bool satellites_in_view_valid;
  bool satellites_used_valid;
};

struct IMUData {
  bool valid;
  float roll;
  float pitch;
  float yaw;
  float acceleration_x;
  float acceleration_y;
  float acceleration_z;
};

struct IMUCaptureRequest {
  uint32_t event_id;
  float acceleration;
  bool remote_capture;
};

struct IMUEvent {
  uint32_t id;
  float acceleration;
  bool capture_complete;
  bool saved;
  char file_name[24];
};

extern QueueHandle_t sensor_queue;
extern QueueHandle_t light_queue;
extern QueueHandle_t lora_tx_queue;
extern QueueHandle_t lora_rx_queue;
extern QueueHandle_t imu_capture_queue;

bool wifi_init();
bool lora_init();
void gps_init();
GPSData gps_get_data();
String gps_lora_json();
String local_readings_json();
bool imu_init();
bool imu_i2c_bus_ready();
IMUData imu_get_data();
String imu_lora_json();
IMUEvent imu_get_event();
void imu_record_event(uint32_t event_id, float acceleration);
void imu_complete_event_capture(uint32_t event_id, bool saved, const char *file_name);
String imu_event_lora_json(uint32_t event_id, float acceleration, bool saved,
                           const char *file_name);
void lora_queue_imu_event(const String &event_json);
void lora_queue_remote_capture_result(uint32_t request_id, bool saved,
                                      const char *file_name);
void showSettings();

void BME_read(uint8_t reg, uint8_t *buf, uint8_t len);
void BME_write(int addr, uint8_t val);
bool BME_init();
void read_calib_param();
float adjust_hpa(int32_t adc_P);
float adjust_temp(int32_t adc_T);
float adjust_humi(int32_t adc_H);

bool cam_init(bool use_existing_i2c_bus);
int cam_capture(uint8_t **jpg_buf);
void cam_release(uint8_t *jpg_buf);
bool sd_init();
bool sd_save_buffer(const uint8_t *buf, size_t len, String &file_name);
void imu_capture_task(void *pvParameters);

void sensor_task(void *pvParameters);
void web_task(void *pvParameters);
void light_task(void *pvParameters);
void gps_task(void *pvParameters);
void imu_task(void *pvParameters);
void lora_return_task(void *pvParameters);
void lora_tx_task(void *pvParameters);
void lora_rx_task(void *pvParameters);
void lora_command_task(void *pvParameters);

#endif