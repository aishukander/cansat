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
const uint8_t lora_m0 = D10;
const uint8_t lora_m1 = D11;
constexpr uint8_t lora_address_high = 0x00;
constexpr uint8_t lora_group = 0x01;
constexpr uint8_t lora_channel = 0x01;

constexpr uint32_t wifi_connect_timeout_ms = 20000;

const uint8_t web_port = 80;
const int last_sd_file_index = 9999;

struct SensorData {
  float hpa;
  float temp;
  float humi;
};

extern QueueHandle_t sensor_queue;
extern QueueHandle_t light_queue;
extern QueueHandle_t lora_tx_queue;
extern QueueHandle_t lora_rx_queue;

bool wifi_init();
bool lora_init();
String local_readings_json();
void showSettings();

void BME_read(uint8_t reg, uint8_t *buf, uint8_t len);
void BME_write(int addr, uint8_t val);
bool BME_init();
void read_calib_param();
float adjust_hpa(int32_t adc_P);
float adjust_temp(int32_t adc_T);
float adjust_humi(int32_t adc_H);

bool cam_init();
int cam_capture(uint8_t **jpg_buf);
void cam_release(uint8_t *jpg_buf);
bool sd_init();
bool sd_save_buffer(const uint8_t *buf, size_t len, String &file_name);

void sensor_task(void *pvParameters);
void web_task(void *pvParameters);
void light_task(void *pvParameters);
void lora_return_task(void *pvParameters);
void lora_tx_task(void *pvParameters);
void lora_rx_task(void *pvParameters);

#endif