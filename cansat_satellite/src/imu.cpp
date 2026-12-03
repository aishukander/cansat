#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "Module.h"

namespace {

uint8_t mpu6050_address = 0x68;
constexpr uint8_t mpu6050_data_register = 0x3B;
constexpr float gravity_m_s2 = 9.80665f;
constexpr float accel_lsb_per_g = 16384.0f;
constexpr float gyro_lsb_per_dps = 131.0f;
constexpr float degrees_per_radian = 57.2957795f;

portMUX_TYPE imu_mux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE imu_event_mux = portMUX_INITIALIZER_UNLOCKED;
IMUData imu_data{};
IMUEvent imu_event{};
bool imu_i2c_initialized = false;
float gyro_bias_x = 0.0f;
float gyro_bias_y = 0.0f;
float gyro_bias_z = 0.0f;
float accel_bias_x = 0.0f;
float accel_bias_y = 0.0f;
float accel_bias_z = 0.0f;

bool write_register(uint8_t address, uint8_t value) {
  Wire1.beginTransmission(mpu6050_address);
  Wire1.write(address);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

int16_t read_int16(const uint8_t *data) {
  const uint16_t value = (static_cast<uint16_t>(data[0]) << 8) | data[1];
  return static_cast<int16_t>(value);
}

bool read_sample(int16_t values[7]) {
  Wire1.beginTransmission(mpu6050_address);
  Wire1.write(mpu6050_data_register);
  if (Wire1.endTransmission(false) != 0 ||
      Wire1.requestFrom(mpu6050_address, static_cast<uint8_t>(14)) != 14) {
    return false;
  }

  uint8_t data[14];
  for (size_t i = 0; i < sizeof(data); ++i) {
    if (Wire1.available() == 0) return false;
    data[i] = static_cast<uint8_t>(Wire1.read());
  }

  for (size_t i = 0; i < 3; ++i) {
    values[i] = read_int16(&data[i * 2]);
    values[i + 4] = read_int16(&data[i * 2 + 8]);
  }
  return true;
}

void store_imu_data(const IMUData &updated) {
  portENTER_CRITICAL(&imu_mux);
  imu_data = updated;
  portEXIT_CRITICAL(&imu_mux);
}

float wrap_degrees(float angle) {
  while (angle > 180.0f) angle -= 360.0f;
  while (angle <= -180.0f) angle += 360.0f;
  return angle;
}

}

bool imu_init() {
  if (!Wire1.begin(SDA, SCL, 100000)) {
    Serial.println("IMU I2C bus initialization failed.");
    return false;
  }
  imu_i2c_initialized = true;

  Wire1.beginTransmission(mpu6050_address);
  if (Wire1.endTransmission() != 0) {
    mpu6050_address = 0x69;
    Wire1.beginTransmission(mpu6050_address);
    if (Wire1.endTransmission() != 0) {
      Serial.println("MPU6050 not found at I2C address 0x68 or 0x69; check SDA/SCL and power.");
      return false;
    }
  }

  if (!write_register(0x6B, 0x00) ||  // Wake up
      !write_register(0x19, 0x09) ||  // 100 Hz sample rate
      !write_register(0x1A, 0x03) ||  // DLPF
      !write_register(0x1B, 0x00) ||  // +/-250 degrees/s
      !write_register(0x1C, 0x00)) {  // +/-2 g
    Serial.println("MPU6050 configuration failed.");
    return false;
  }

  Serial.println("Keep the IMU still; calibrating zero offsets...");
  constexpr size_t calibration_samples = 100;
  double accel_sum_x = 0.0;
  double accel_sum_y = 0.0;
  double accel_sum_z = 0.0;
  double gyro_sum_x = 0.0;
  double gyro_sum_y = 0.0;
  double gyro_sum_z = 0.0;
  for (size_t i = 0; i < calibration_samples; ++i) {
    int16_t raw[7];
    if (!read_sample(raw)) {
      Serial.println("MPU6050 zero calibration read failed.");
      return false;
    }
    accel_sum_x += raw[0] * gravity_m_s2 / accel_lsb_per_g;
    accel_sum_y += raw[1] * gravity_m_s2 / accel_lsb_per_g;
    accel_sum_z += raw[2] * gravity_m_s2 / accel_lsb_per_g;
    gyro_sum_x += raw[4] / gyro_lsb_per_dps;
    gyro_sum_y += raw[5] / gyro_lsb_per_dps;
    gyro_sum_z += raw[6] / gyro_lsb_per_dps;
    vTaskDelay(pdMS_TO_TICKS(10));
  }

  const float avg_accel_x = accel_sum_x / calibration_samples;
  const float avg_accel_y = accel_sum_y / calibration_samples;
  const float avg_accel_z = accel_sum_z / calibration_samples;
  const float reference_roll = atan2f(avg_accel_y, avg_accel_z);
  const float reference_pitch =
      atan2f(-avg_accel_x, sqrtf(avg_accel_y * avg_accel_y +
                                 avg_accel_z * avg_accel_z));
  accel_bias_x = avg_accel_x + sinf(reference_pitch) * gravity_m_s2;
  accel_bias_y = avg_accel_y -
                 sinf(reference_roll) * cosf(reference_pitch) * gravity_m_s2;
  accel_bias_z = avg_accel_z -
                 cosf(reference_roll) * cosf(reference_pitch) * gravity_m_s2;
  gyro_bias_x = gyro_sum_x / calibration_samples;
  gyro_bias_y = gyro_sum_y / calibration_samples;
  gyro_bias_z = gyro_sum_z / calibration_samples;
  Serial.println("IMU zero calibration complete.");
  return true;
}

bool imu_i2c_bus_ready() {
  return imu_i2c_initialized;
}

IMUData imu_get_data() {
  IMUData current;
  portENTER_CRITICAL(&imu_mux);
  current = imu_data;
  portEXIT_CRITICAL(&imu_mux);
  return current;
}

IMUEvent imu_get_event() {
  IMUEvent current;
  portENTER_CRITICAL(&imu_event_mux);
  current = imu_event;
  portEXIT_CRITICAL(&imu_event_mux);
  return current;
}

void imu_record_event(uint32_t event_id, float acceleration) {
  portENTER_CRITICAL(&imu_event_mux);
  imu_event = IMUEvent{event_id, acceleration, false, false, {0}};
  portEXIT_CRITICAL(&imu_event_mux);
}

void imu_complete_event_capture(uint32_t event_id, bool saved,
                                const char *file_name) {
  portENTER_CRITICAL(&imu_event_mux);
  if (imu_event.id == event_id) {
    imu_event.capture_complete = true;
    imu_event.saved = saved;
    if (saved && file_name != nullptr) {
      snprintf(imu_event.file_name, sizeof(imu_event.file_name), "%s", file_name);
    }
  }
  portEXIT_CRITICAL(&imu_event_mux);
}

String imu_event_lora_json(uint32_t event_id, float acceleration, bool saved,
                           const char *file_name) {
  String json;
  json.reserve(128);
  json = "{\"event\":\"accel_limit\",\"id\":";
  json += String(event_id);
  json += ",\"acceleration\":";
  json += String(acceleration, 2);
  json += ",\"saved\":";
  json += saved ? "true" : "false";
  json += ",\"file\":\"";
  if (saved && file_name != nullptr) json += file_name;
  json += "\"}";
  return json;
}

String imu_lora_json() {
  const IMUData current = imu_get_data();
  if (!current.valid) return "";

  String json;
  json.reserve(128);
  json = "{\"roll\":";
  json += String(current.roll, 1);
  json += ",\"pitch\":";
  json += String(current.pitch, 1);
  json += ",\"yaw\":";
  json += String(current.yaw, 1);
  json += ",\"ax\":";
  json += String(current.acceleration_x, 2);
  json += ",\"ay\":";
  json += String(current.acceleration_y, 2);
  json += ",\"az\":";
  json += String(current.acceleration_z, 2);
  json += "}";
  return json;
}

void imu_task(void *pvParameters) {
  int16_t raw[7];
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
  float roll_reference = 0.0f;
  float pitch_reference = 0.0f;
  uint32_t last_update_us = micros();
  bool orientation_initialized = false;
  bool read_error_reported = false;
  bool over_limit_timer_started = false;
  uint32_t last_capture_ms = 0;
  uint32_t last_over_limit_ms = 0;
  uint32_t event_id = 0;

  for (;;) {
    if (read_sample(raw)) {
      read_error_reported = false;
      const uint32_t now_us = micros();
      float dt = static_cast<uint32_t>(now_us - last_update_us) / 1000000.0f;
      last_update_us = now_us;
      if (dt > 0.1f) dt = 0.1f;

      const float acceleration_x =
          raw[0] * gravity_m_s2 / accel_lsb_per_g - accel_bias_x;
      const float acceleration_y =
          raw[1] * gravity_m_s2 / accel_lsb_per_g - accel_bias_y;
      const float acceleration_z =
          raw[2] * gravity_m_s2 / accel_lsb_per_g - accel_bias_z;
      const float gyro_x = raw[4] / gyro_lsb_per_dps - gyro_bias_x;
      const float gyro_y = raw[5] / gyro_lsb_per_dps - gyro_bias_y;
      const float gyro_z = raw[6] / gyro_lsb_per_dps - gyro_bias_z;

      const float accel_roll =
          atan2f(acceleration_y, acceleration_z) * degrees_per_radian;
      const float accel_pitch =
          atan2f(-acceleration_x, sqrtf(acceleration_y * acceleration_y +
                                       acceleration_z * acceleration_z)) *
          degrees_per_radian;

      if (!orientation_initialized) {
        roll = accel_roll;
        pitch = accel_pitch;
        roll_reference = roll;
        pitch_reference = pitch;
        yaw = 0.0f;
        orientation_initialized = true;
      } else {
        roll = 0.98f * (roll + gyro_x * dt) + 0.02f * accel_roll;
        pitch = 0.98f * (pitch + gyro_y * dt) + 0.02f * accel_pitch;
        yaw = wrap_degrees(yaw + gyro_z * dt);
      }

      const float roll_radians = roll / degrees_per_radian;
      const float pitch_radians = pitch / degrees_per_radian;
      const float gravity_x = -sinf(pitch_radians) * gravity_m_s2;
      const float gravity_y =
          sinf(roll_radians) * cosf(pitch_radians) * gravity_m_s2;
      const float gravity_z =
          cosf(roll_radians) * cosf(pitch_radians) * gravity_m_s2;

      IMUData updated{
        true,
        wrap_degrees(roll - roll_reference),
        wrap_degrees(pitch - pitch_reference),
        yaw,
        acceleration_x - gravity_x,
        acceleration_y - gravity_y,
        acceleration_z - gravity_z
      };
      store_imu_data(updated);

      const float acceleration_magnitude =
          sqrtf(updated.acceleration_x * updated.acceleration_x +
                updated.acceleration_y * updated.acceleration_y +
                updated.acceleration_z * updated.acceleration_z);
      const uint32_t now_ms = millis();
      if (acceleration_magnitude > imu_acceleration_limit_m_s2) {
        if (over_limit_timer_started &&
            static_cast<uint32_t>(now_ms - last_over_limit_ms) >=
                imu_activity_timeout_ms) {
          over_limit_timer_started = false;
        }
        last_over_limit_ms = now_ms;
        if (!over_limit_timer_started) {
          over_limit_timer_started = true;
          last_capture_ms = now_ms;
        } else if (static_cast<uint32_t>(now_ms - last_capture_ms) >=
                   imu_capture_interval_ms) {
          last_capture_ms = now_ms;
          ++event_id;
          imu_record_event(event_id, acceleration_magnitude);
          const IMUCaptureRequest request{event_id, acceleration_magnitude, false};
          if (imu_capture_queue == nullptr ||
              xQueueSend(imu_capture_queue, &request, 0) != pdPASS) {
            Serial.println("IMU event capture queue full; image was not queued.");
            imu_complete_event_capture(event_id, false, nullptr);
            lora_queue_imu_event(
                imu_event_lora_json(event_id, acceleration_magnitude, false, nullptr));
          }
        }
      } else if (over_limit_timer_started &&
                 static_cast<uint32_t>(now_ms - last_over_limit_ms) >=
                     imu_activity_timeout_ms) {
        over_limit_timer_started = false;
      }
    } else if (!read_error_reported) {
      Serial.println("MPU6050 sample read failed.");
      read_error_reported = true;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
