#include <Arduino.h>
#include <WiFi.h>
#include "Module.h"

QueueHandle_t lora_rx_queue = nullptr;

static void restart(const char *message) {
  Serial.println(message);
  vTaskDelay(pdMS_TO_TICKS(1000));
  ESP.restart();
}

void setup() {
  Serial.begin(115200);

  if (!wifi_init()) restart("wifi connect failed, restarting...");

  lora_rx_queue = xQueueCreate(10, sizeof(String *));
  if (lora_rx_queue == nullptr) restart("Queue creation failed, restarting...");

  if (!lora_init()) restart("LoRa initialization failed, restarting...");

  if (xTaskCreate(web_task, "Web_Server", 8192, NULL, 1, NULL) != pdPASS ||
      xTaskCreate(lora_rx_task, "LoRa_RX", 4096, NULL, 2, NULL) != pdPASS) {
    restart("Task creation failed, restarting...");
  }
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}

bool wifi_init() {
  Serial.print("connecting to WiFi SSID: ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);
  const uint32_t startTime = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - startTime >= wifi_connect_timeout_ms) {
      Serial.println("\nWiFi connection timeout.");
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    Serial.print(".");
  }

  Serial.print("\nIP address: ");
  Serial.println(WiFi.localIP());
  return true;
}
