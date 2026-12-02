#include <Arduino.h>
#include <SPI.h>
#include "Module.h"

namespace {

uint16_t dig_T1;
int16_t dig_T2, dig_T3;
uint16_t dig_P1;
int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
uint8_t dig_H1, dig_H3;
int16_t dig_H2, dig_H4, dig_H5;
int8_t dig_H6;
int32_t t_fine;

}

void sensor_task(void *pvParameters) {
  uint8_t data[8];
  for (;;) {
    BME_read(0xF7, data, 8);
    int hpaRaw  = (((uint32_t)data[0]) << 12)
                | (((uint32_t)data[1]) << 4)
                | (((uint32_t)data[2]) >> 4);
    int tempRaw = (((uint32_t)data[3]) << 12)
                | (((uint32_t)data[4]) << 4)
                | (((uint32_t)data[5]) >> 4);
    int humiRaw = (((uint32_t)data[6]) << 8)
                | (((uint32_t)data[7]));

    SensorData reading = {
      1013.25f - (hpaRaw - 411000) * 0.00171f,
      25.0f + (tempRaw - 520000) * 0.000315f,
      constrain((humiRaw - 21000) * 0.0055f, 0.0f, 100.0f)
    };
    if (xQueueOverwrite(sensor_queue, &reading) != pdPASS) {
      Serial.println("Sensor queue update failed.");
    }
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

bool BME_init() {
  pinMode(bme_cs, OUTPUT);
  digitalWrite(bme_cs, HIGH);
  
  SPI.begin();
  
  uint8_t id;
  BME_read(0xD0, &id, 1);
  Serial.printf("BME id: 0x%02x\n", id);
  if (id != 0x60) {
    Serial.println("SPI error");
    return false;
  }
  //  setup measuring modes
  BME_write(0xF2, 0x01);  //  humi sampling x1
  BME_write(0xF4, 0x27);  //  temp/hpa sampling x1
  BME_write(0xF5, 0x00);  //  0.5ms, no-filter
  
  read_calib_param();
  return true;
}

void BME_write(int addr, uint8_t val) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(bme_cs, LOW);
  SPI.transfer(addr & 0x7F);
  SPI.transfer(val);
  digitalWrite(bme_cs, HIGH);
  SPI.endTransaction();
}

void BME_read(uint8_t addr, uint8_t *buf, uint8_t len) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(bme_cs, LOW);
  SPI.transfer(addr | 0x80);
  for (int i = 0; i < len; i ++) {
    buf[i] = SPI.transfer(0x00);
  }
  digitalWrite(bme_cs, HIGH);
  SPI.endTransaction();
}

void read_calib_param() {
  uint8_t buf[26];
  BME_read(0x88, buf, 26); // 0x88〜0xA1
  dig_T1 = (uint16_t)(buf[ 1] << 8) | buf[ 0];
  dig_T2 = (int16_t) (buf[ 3] << 8) | buf[ 2];
  dig_T3 = (int16_t) (buf[ 5] << 8) | buf[ 4];
  dig_P1 = (uint16_t)(buf[ 7] << 8) | buf[ 6];
  dig_P2 = (int16_t) (buf[ 9] << 8) | buf[ 8];
  dig_P3 = (int16_t) (buf[11] << 8) | buf[10];
  dig_P4 = (int16_t) (buf[13] << 8) | buf[12];
  dig_P5 = (int16_t) (buf[15] << 8) | buf[14];
  dig_P6 = (int16_t) (buf[17] << 8) | buf[16];
  dig_P7 = (int16_t) (buf[19] << 8) | buf[18];
  dig_P8 = (int16_t) (buf[21] << 8) | buf[20];
  dig_P9 = (int16_t) (buf[23] << 8) | buf[22];
  dig_H1 = buf[25]; // 0xA1
  uint8_t hbuf[7];
  BME_read(0xE1, hbuf, 7); // 0xE1〜0xE7
  dig_H2 = (int16_t)(hbuf[1] << 8) | hbuf[0];
  dig_H3 = hbuf[2];
  dig_H4 = ((int16_t)(int8_t)hbuf[3] << 4) | (hbuf[4] & 0x0F);
  dig_H5 = ((int16_t)(int8_t)hbuf[5] << 4) | (hbuf[4] >> 4);
  dig_H6 = (int8_t)hbuf[6];
}

float adjust_hpa(int32_t adc_P) {
  float var1 = ((float)t_fine / 2.0) - 64000.0;
  float var2 = var1 * var1 * ((float)dig_P6) / 32768.0;
  var2 = var2 + var1 * ((float)dig_P5) * 2.0;
  var2 = (var2 / 4.0) + (((float)dig_P4) * 65536.0);
  var1 = (((float)dig_P3) * var1 * var1 / 524288.0 + ((float)dig_P2) * var1) / 524288.0;
  var1 = (1.0 + var1 / 32768.0) * ((float)dig_P1);
  if (var1 == 0.0) return 0.0;
  float p = 1048576.0 - (float)adc_P;
  p = (p - (var2 / 4096.0)) * 6250.0 / var1;
  var1 = ((float)dig_P9) * p * p / 2147483648.0;
  var2 = p * ((float)dig_P8) / 32768.0;
  p = p + (var1 + var2 + ((float)dig_P7)) / 16.0;
  return p / 100.0; // Pa to hPa
}

float adjust_temp(int32_t adc_T) {
  float var1 = (((float)adc_T) / 16384.0 - ((float)dig_T1) / 1024.0) * ((float)dig_T2);
  float var2 = ((((float)adc_T) / 131072.0 - ((float)dig_T1) / 8192.0) *
                (((float)adc_T) / 131072.0 - ((float)dig_T1) / 8192.0)) * ((float)dig_T3);
  t_fine = (int32_t)(var1 + var2);
  return (var1 + var2) / 5120.0;
}

float adjust_humi(int32_t adc_H) {
  float var_H = (((float)t_fine) - 76800.0);
  var_H = (adc_H - (((float)dig_H4) * 64.0 + ((float)dig_H5) / 16384.0 * var_H)) *
          ((float)dig_H2) / 65536.0 * (1.0 + ((float)dig_H6) / 67108864.0 * var_H *
                                      (1.0 + ((float)dig_H3) / 67108864.0 * var_H));
  var_H = var_H * (1.0 - ((float)dig_H1) * var_H / 524288.0);
  if (var_H > 100.0) var_H = 100.0;
  else if (var_H < 0.0) var_H = 0.0;
  return var_H;
}