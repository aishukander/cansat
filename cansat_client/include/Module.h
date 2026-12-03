#ifndef MODULE_H
#define MODULE_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "secrets.h"

const uint8_t lora_rx = RX;
const uint8_t lora_tx = TX;
const uint8_t lora_m0 = D10;
const uint8_t lora_m1 = D11;
//  必須和發送端相同
constexpr uint8_t lora_address_high = 0x00;
constexpr uint8_t lora_group = 0x01;
constexpr uint8_t lora_channel = 0x01;

constexpr uint32_t wifi_connect_timeout_ms = 20000;
constexpr uint32_t remote_capture_timeout_ms = 30000;
const uint8_t web_port = 80;

extern QueueHandle_t lora_rx_queue;
extern volatile uint32_t lora_rx_bytes;

bool wifi_init();
bool lora_init();
bool lora_send_capture_command(uint32_t request_id);

void lora_rx_task(void *pvParameters);
void web_task(void *pvParameters);

#endif
