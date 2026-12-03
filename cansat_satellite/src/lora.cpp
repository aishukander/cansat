#include <Arduino.h>
#include "Module.h"

HardwareSerial& Lora_Serial = Serial1;

void lora_queue_imu_event(const String &event_json) {
  if (lora_tx_queue == nullptr) {
    Serial.println("LoRa TX queue is unavailable; IMU event was not sent.");
    return;
  }
  String* event_tx_data = new String(event_json);
  if (event_tx_data == nullptr) {
    Serial.println("Failed to allocate IMU event LoRa TX data.");
  } else if (xQueueSend(lora_tx_queue, &event_tx_data, portMAX_DELAY) != pdPASS) {
    Serial.println("Failed to send IMU event to lora_tx_queue.");
    delete event_tx_data;
  }
}

void lora_return_task(void *pvParameters) {
  for (;;) {
    String* lora_tx_data = new String(local_readings_json());
    if (lora_tx_data == nullptr) {
      Serial.println("Failed to allocate LoRa TX data.");
    } else if (xQueueSend(lora_tx_queue, &lora_tx_data, portMAX_DELAY) != pdPASS) {
      Serial.println("Failed to send data to lora_tx_queue.");
      delete lora_tx_data;
    }

    const String gps_data = gps_lora_json();
    if (gps_data.length() > 0) {
      String* gps_tx_data = new String(gps_data);
      if (gps_tx_data == nullptr) {
        Serial.println("Failed to allocate GPS LoRa TX data.");
      } else if (xQueueSend(lora_tx_queue, &gps_tx_data, portMAX_DELAY) != pdPASS) {
        Serial.println("Failed to send GPS data to lora_tx_queue.");
        delete gps_tx_data;
      }
    }

    const String imu_data = imu_lora_json();
    if (imu_data.length() > 0) {
      String* imu_tx_data = new String(imu_data);
      if (imu_tx_data == nullptr) {
        Serial.println("Failed to allocate IMU LoRa TX data.");
      } else if (xQueueSend(lora_tx_queue, &imu_tx_data, portMAX_DELAY) != pdPASS) {
        Serial.println("Failed to send IMU data to lora_tx_queue.");
        delete imu_tx_data;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

void lora_tx_task(void *pvParameters) {
  String* lora_tx_data = nullptr;

  for (;;) {
    if (xQueueReceive(lora_tx_queue, &lora_tx_data, portMAX_DELAY) == pdPASS) {
      if (lora_tx_data == nullptr) {
        continue;
      }

      //  資料加上 \r\n 超過 200 bytes 會被分割
      if (lora_tx_data->length() + 2 > 200) {
        Serial.printf("Warning: LoRa data too long (%u bytes)\n", lora_tx_data->length());
      }

      Lora_Serial.write(lora_address_high);
      Lora_Serial.write(lora_group);
      Lora_Serial.write(lora_channel);
      Lora_Serial.println(*lora_tx_data);
      Lora_Serial.flush();
      Serial.print("Sent over LoRa: ");
      Serial.println(*lora_tx_data);
      //  沒有接 AUX，依長度等模組把這一包送完，避免和下一包黏在一起
      vTaskDelay(pdMS_TO_TICKS(300 + lora_tx_data->length() * 8));
      delete lora_tx_data;
      lora_tx_data = nullptr;
    }
  }
}

void lora_rx_task(void *pvParameters) {
  for (;;) {
    if (Lora_Serial.available()) {
      String* data = new String(Lora_Serial.readStringUntil('\n'));

      if (data == nullptr) {
        Serial.println("Failed to allocate LoRa RX data.");
        continue;
      }
      data->trim();  //  去掉 println 留下的 \r

      Serial.print("Received from LoRa: ");
      Serial.println(*data);

      if (xQueueSend(lora_rx_queue, &data, portMAX_DELAY) != pdPASS) {
        Serial.println("Failed to send data to lora_rx_queue.");
        delete data;
        continue;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

bool lora_init() {
  pinMode(lora_m0, OUTPUT);
  pinMode(lora_m1, OUTPUT);
  digitalWrite(lora_m0, HIGH);   //  設定模式
  digitalWrite(lora_m1, HIGH);

  Lora_Serial.begin(9600, SERIAL_8N1, lora_rx, lora_tx);
  vTaskDelay(pdMS_TO_TICKS(500));

  while (Lora_Serial.available()) Lora_Serial.read();

  uint8_t writeCmd[11] = {0xC0, 0x00, 8,
                          lora_address_high, lora_group, 0x70, 0x01,
                          lora_channel, 0x43, 0x00, 0x00};
  Lora_Serial.write(writeCmd, 11);
  Lora_Serial.flush();

  //  回應應為 C1 00 08 + 設定值 (最多等 1 秒)
  uint8_t res[11] = {0};
  size_t n = Lora_Serial.readBytes(res, 11);

  Serial.print("Configuring: ");
  for (size_t i = 0; i < n; i++) Serial.printf("0x%02X ", res[i]);
  Serial.println();

  bool ok = n == 11 && res[0] == 0xC1 &&
            memcmp(&res[3], &writeCmd[3], 6) == 0;

  digitalWrite(lora_m0, LOW);    //  一般傳輸模式
  digitalWrite(lora_m1, LOW);
  vTaskDelay(pdMS_TO_TICKS(100));
  while (Lora_Serial.available()) Lora_Serial.read();

  if (!ok) Serial.println("LoRa config failed.");
  return ok;
}

//  除錯用：只能在設定模式 (M0、M1 為 HIGH) 下呼叫
void showSettings() {
  while (Lora_Serial.available()) Lora_Serial.read();
  uint8_t readCmd[3] = {0xC1, 0x00, 8};
  Lora_Serial.write(readCmd, 3);
  vTaskDelay(pdMS_TO_TICKS(500));
  int count = 0;
  while (Lora_Serial.available()) {
    Serial.printf("0x%02X ", Lora_Serial.read());
    count++;
  }
  if (count == 0) Serial.print("(No response)");
  Serial.println();
}
