#include <Arduino.h>
#include <stdint.h>
#include <string.h>
#include "Module.h"

HardwareSerial& Lora_Serial = Serial1;

namespace {

constexpr size_t recent_capture_id_count = 8;
struct CaptureRequestState {
  uint32_t request_id = 0;
  bool completed = false;
  bool saved = false;
  char file_name[24] = {};
};

CaptureRequestState capture_requests[recent_capture_id_count] = {};
size_t recent_capture_id_next = 0;
portMUX_TYPE capture_requests_mux = portMUX_INITIALIZER_UNLOCKED;

void queue_lora_message(const String &message) {
  if (lora_tx_queue == nullptr) {
    Serial.println("LoRa TX queue is unavailable; event was not sent.");
    return;
  }
  String *tx_data = new String(message);
  if (tx_data == nullptr) {
    Serial.println("Failed to allocate LoRa TX data.");
  } else if (xQueueSendToFront(lora_tx_queue, &tx_data, portMAX_DELAY) != pdPASS) {
    Serial.println("Failed to queue LoRa TX data.");
    delete tx_data;
  }
}

bool get_capture_request(uint32_t request_id, CaptureRequestState &state) {
  bool found = false;
  portENTER_CRITICAL(&capture_requests_mux);
  for (const CaptureRequestState &cached : capture_requests) {
    if (cached.request_id == request_id) {
      state = cached;
      found = true;
      break;
    }
  }
  portEXIT_CRITICAL(&capture_requests_mux);
  return found;
}

void remember_capture_request(uint32_t request_id) {
  portENTER_CRITICAL(&capture_requests_mux);
  capture_requests[recent_capture_id_next] = {request_id, false, false, {}};
  recent_capture_id_next = (recent_capture_id_next + 1) % recent_capture_id_count;
  portEXIT_CRITICAL(&capture_requests_mux);
}

void remember_capture_result(uint32_t request_id, bool saved, const char *file_name) {
  portENTER_CRITICAL(&capture_requests_mux);
  CaptureRequestState *state = nullptr;
  for (CaptureRequestState &cached : capture_requests) {
    if (cached.request_id == request_id) {
      state = &cached;
      break;
    }
  }
  if (state == nullptr) {
    state = &capture_requests[recent_capture_id_next];
    recent_capture_id_next = (recent_capture_id_next + 1) % recent_capture_id_count;
    state->request_id = request_id;
  }
  state->completed = true;
  state->saved = saved;
  state->file_name[0] = '\0';
  if (saved && file_name != nullptr) {
    strncpy(state->file_name, file_name, sizeof(state->file_name) - 1);
    state->file_name[sizeof(state->file_name) - 1] = '\0';
  }
  portEXIT_CRITICAL(&capture_requests_mux);
}

bool parse_remote_capture_command(const String &command, uint32_t &request_id) {
  constexpr char prefix[] = "CMD,CAPTURE,";
  if (!command.startsWith(prefix)) return false;

  const String id_text = command.substring(sizeof(prefix) - 1);
  if (id_text.length() == 0) return false;

  uint32_t parsed_id = 0;
  for (size_t i = 0; i < id_text.length(); ++i) {
    const char digit = id_text[i];
    if (digit < '0' || digit > '9') return false;
    const uint32_t value = static_cast<uint32_t>(digit - '0');
    if (parsed_id > (UINT32_MAX - value) / 10) return false;
    parsed_id = parsed_id * 10 + value;
  }
  if (parsed_id == 0) return false;

  request_id = parsed_id;
  return true;
}

}

void lora_queue_imu_event(const String &event_json) {
  queue_lora_message(event_json);
}

void lora_queue_remote_capture_result(uint32_t request_id, bool saved,
                                      const char *file_name) {
  remember_capture_result(request_id, saved, file_name);
  String json;
  json.reserve(128);
  json = "{\"event\":\"remote_capture\",\"id\":";
  json += String(request_id);
  json += ",\"saved\":";
  json += saved ? "true" : "false";
  json += ",\"file\":\"";
  if (saved && file_name != nullptr) json += file_name;
  json += "\"}";
  queue_lora_message(json);
}

static void queue_remote_capture_ack(uint32_t request_id) {
  String json;
  json.reserve(80);
  json = "{\"event\":\"remote_capture\",\"id\":";
  json += String(request_id);
  json += ",\"status\":\"accepted\"}";
  queue_lora_message(json);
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

void lora_command_task(void *pvParameters) {
  for (;;) {
    String *command = nullptr;
    if (xQueueReceive(lora_rx_queue, &command, portMAX_DELAY) != pdPASS ||
        command == nullptr) {
      continue;
    }

    uint32_t request_id = 0;
    if (parse_remote_capture_command(*command, request_id)) {
      CaptureRequestState cached;
      if (get_capture_request(request_id, cached)) {
        if (cached.completed) {
          lora_queue_remote_capture_result(
              request_id, cached.saved,
              cached.saved ? cached.file_name : nullptr);
        } else {
          queue_remote_capture_ack(request_id);
        }
      } else {
        remember_capture_request(request_id);
        const IMUCaptureRequest request{request_id, 0.0f, true};
        if (imu_capture_queue != nullptr &&
            xQueueSend(imu_capture_queue, &request, 0) == pdPASS) {
          queue_remote_capture_ack(request_id);
        } else {
          Serial.println("Remote capture queue full; request rejected.");
          lora_queue_remote_capture_result(request_id, false, nullptr);
        }
      }
    } else if (command->startsWith("CMD,")) {
      Serial.printf("Unknown or invalid LoRa command: %s\n", command->c_str());
    }
    delete command;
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
