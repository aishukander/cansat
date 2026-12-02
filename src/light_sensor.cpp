#include <Arduino.h>
#include "Module.h"

void light_task(void *pvParameters) {
  for (;;) {
    uint16_t lightValue = analogRead(light_sensor);
    if (xQueueOverwrite(light_queue, &lightValue) != pdPASS) {
      Serial.println("Light queue update failed.");
    }
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}