#include <Arduino.h>
#include "Module.h"

HardwareSerial& Lora_Serial = Serial1;
volatile uint32_t lora_rx_bytes = 0;

bool lora_send_capture_command(uint32_t request_id) {
  if (request_id == 0) return false;
  String command = "CMD,CAPTURE,";
  command += String(request_id);

  size_t address_written = Lora_Serial.write(lora_address_high);
  address_written += Lora_Serial.write(lora_group);
  address_written += Lora_Serial.write(lora_channel);
  const size_t payload_written = Lora_Serial.println(command);
  Lora_Serial.flush();
  return address_written == 3 && payload_written == command.length() + 2;
}

bool lora_init() {
  pinMode(lora_m0, OUTPUT);
  pinMode(lora_m1, OUTPUT);
  digitalWrite(lora_m0, HIGH);   //  設定模式
  digitalWrite(lora_m1, HIGH);

  Lora_Serial.setRxBufferSize(1024);  //  必須在 begin 之前
  Lora_Serial.begin(9600, SERIAL_8N1, lora_rx, lora_tx);
  vTaskDelay(pdMS_TO_TICKS(500));
  while (Lora_Serial.available()) Lora_Serial.read();

  uint8_t writeCmd[11] = {0xC0, 0x00, 8,
                          lora_address_high, lora_group, 0x70, 0x01,
                          lora_channel, 0x43, 0x00, 0x00};
  Lora_Serial.write(writeCmd, 11);
  Lora_Serial.flush();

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
  return ok;
}

//  一次收一行，放進佇列交給 web_task
void lora_rx_task(void *pvParameters) {
  String line;
  line.reserve(256);

  for (;;) {
    while (Lora_Serial.available()) {
      const char c = static_cast<char>(Lora_Serial.read());
      lora_rx_bytes = lora_rx_bytes + 1;

      if (c == '\n') {
        if (line.length() > 0) {
          Serial.print("Received from LoRa: ");
          Serial.println(line);
          String *data = new String(line);
          if (xQueueSend(lora_rx_queue, &data, 0) != pdPASS) {
            Serial.println("lora_rx_queue full, data dropped.");
            delete data;
          }
        }
        line = "";
      } else if (c >= 32 && c <= 126) {  //  略過 \r 和雜訊位元組
        if (line.length() >= 256) line = "";
        line += c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
