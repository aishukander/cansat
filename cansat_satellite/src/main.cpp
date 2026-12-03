#include <Arduino.h>
#include <WiFi.h>
#include "Module.h"

QueueHandle_t sensor_queue = nullptr;
QueueHandle_t light_queue = nullptr;
QueueHandle_t lora_tx_queue = nullptr;
QueueHandle_t lora_rx_queue = nullptr;
QueueHandle_t imu_capture_queue = nullptr;

void setup() {
  Serial.begin(115200);

  pinMode(board_led, OUTPUT);

  if (!wifi_init()) {
    Serial.println("wifi connect failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }

  if (!BME_init()) {
    Serial.println("BME init failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }

  const bool imu_ready = imu_init();

  if (!cam_init(imu_i2c_bus_ready())) {
    Serial.println("Camera init failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }

  if (!sd_init()) {
    Serial.println("SD card unavailable; captures cannot be saved.");
  }

  sensor_queue = xQueueCreate(1, sizeof(SensorData));
  if (sensor_queue == nullptr) {
    Serial.println("Sensor queue creation failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }

  light_queue = xQueueCreate(1, sizeof(uint16_t));
  if (light_queue == nullptr) {
    Serial.println("Light queue creation failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }

  lora_tx_queue = xQueueCreate(5, sizeof(String *));
  lora_rx_queue = xQueueCreate(5, sizeof(String *));
  if (lora_tx_queue == nullptr || lora_rx_queue == nullptr || !lora_init()) {
    Serial.println("LoRa initialization failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }

  imu_capture_queue = xQueueCreate(5, sizeof(IMUCaptureRequest));
  if (imu_capture_queue == nullptr) {
    Serial.println("Image capture queue creation failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }

  gps_init();

  xTaskCreate(sensor_task, "Sensors", 2048, NULL, 1, NULL);
  xTaskCreate(web_task, "Web_Server", 8192, NULL, 1, NULL);
  xTaskCreate(light_task, "Light", 2048, NULL, 1, NULL);
  if (xTaskCreate(gps_task, "GPS", 3072, NULL, 1, NULL) != pdPASS) {
    Serial.println("GPS task creation failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }
  if (imu_ready && xTaskCreate(imu_task, "IMU", 3072, NULL, 1, NULL) != pdPASS) {
    Serial.println("IMU task creation failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }
  if (xTaskCreate(imu_capture_task, "Image_Capture", 4096, NULL, 1, NULL) != pdPASS) {
    Serial.println("Image capture task creation failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }
  xTaskCreate(lora_return_task, "LoRa_Return", 2048, NULL, 1, NULL);
  xTaskCreate(lora_tx_task, "LoRa_TX", 2048, NULL, 1, NULL);
  if (xTaskCreate(lora_rx_task, "LoRa_RX", 4096, NULL, 1, NULL) != pdPASS ||
      xTaskCreate(lora_command_task, "LoRa_Command", 2048, NULL, 1, NULL) != pdPASS) {
    Serial.println("LoRa receive task creation failed, restarting...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP.restart();
    return;
  }

  for(uint8_t i = 0; i < 4; ++i) {
    digitalWrite(board_led, HIGH);
    vTaskDelay(200 / portTICK_PERIOD_MS);
    digitalWrite(board_led, LOW);
    vTaskDelay(200 / portTICK_PERIOD_MS);
  }
}

void loop() {
}

bool wifi_init() {
  Serial.println();
  Serial.print("connecting to WiFi SSID: ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);
  const uint32_t startTime = millis();

  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - startTime >= wifi_connect_timeout_ms) {
      Serial.println();
      Serial.println("WiFi connection timeout.");
      return false;
    }

    vTaskDelay(500 / portTICK_PERIOD_MS);
    Serial.print(".");
  }

  Serial.println("");
  Serial.println("WiFi connected.");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
  return true;
}