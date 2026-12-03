#include <Arduino.h>
#include "Module.h"

HardwareSerial& Lora_Serial = Serial1;

void lora_return_task(void *pvParameters) {
	for (;;) {
		String* lora_tx_data = new String(local_readings_json());
		if (lora_tx_data == nullptr) {
			Serial.println("Failed to allocate LoRa TX data.");
		} else if (xQueueSend(lora_tx_queue, &lora_tx_data, portMAX_DELAY) != pdPASS) {
			Serial.println("Failed to send data to lora_tx_queue.");
			delete lora_tx_data;
		}
		vTaskDelay(2000 / portTICK_PERIOD_MS);
	}
}

void lora_tx_task(void *pvParameters) {
	String* lora_tx_data = nullptr;

  for (;;) {
		if (xQueueReceive(lora_tx_queue, &lora_tx_data, portMAX_DELAY) == pdPASS) {
			if (lora_tx_data == nullptr) {
				continue;
			}

			Lora_Serial.write(lora_address_high);
			Lora_Serial.write(lora_group);
			Lora_Serial.write(lora_channel);
			Lora_Serial.println(*lora_tx_data);
			Lora_Serial.flush();
			Serial.print("Sent over LoRa: ");
			Serial.println(*lora_tx_data);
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

			Serial.print("Received from LoRa: ");
			Serial.println(*data);

			if(xQueueSend(lora_rx_queue, &data, portMAX_DELAY) != pdPASS) {
				Serial.println("Failed to send data to lora_rx_queue.");
				delete data;
				continue;
			}
		}
		vTaskDelay(100 / portTICK_PERIOD_MS);
	}
}

bool lora_init() {
  pinMode(lora_m0, OUTPUT);
  pinMode(lora_m1, OUTPUT);

  digitalWrite(lora_m0, HIGH);
  digitalWrite(lora_m1, HIGH);

  Lora_Serial.begin(9600, SERIAL_8N1, lora_rx, lora_tx);
  vTaskDelay(500 / portTICK_PERIOD_MS);

  if (!Lora_Serial) {
	Serial.println("LoRa serial init failed.");
	return false;
  }

  while (Lora_Serial.available()) Lora_Serial.read();

  uint8_t writeCmd[11] = {0xC0, 0x00, 8,
                          lora_address_high, lora_group, 0x70, lora_channel, 0x00, 0x43, 0x00, 0x00};
  Lora_Serial.write(writeCmd, 11);
  delay(500);
  Serial.print("  Configuring: ");
  while (Lora_Serial.available()) {
    Serial.printf("0x%02X ", Lora_Serial.read());
  }
  Serial.println();

  Serial.print("  Current settings: ");
  showSettings();
  Serial.println();

  digitalWrite(lora_m0, LOW);
  digitalWrite(lora_m1, LOW);

  return true;
}

void showSettings() {
  //  clear buffer
  while (Lora_Serial.available()) Lora_Serial.read();
  //  send command
  uint8_t readCmd[3] = {0xC1, 0x00, 8};
  Lora_Serial.write(readCmd, 3);
  delay(500);
  //  receive response
  int count = 0;
  while (Lora_Serial.available()) {
    Serial.printf("0x%02X ", Lora_Serial.read());
    count++;
  }
  if (count == 0) Serial.print("(No response)");
  Serial.println();
}