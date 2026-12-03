#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "Module.h"

namespace {

HardwareSerial& GPS_Serial = Serial2;
portMUX_TYPE gps_mux = portMUX_INITIALIZER_UNLOCKED;
GPSData gps_data{};

size_t split_nmea_fields(char *line, char **fields, size_t max_fields) {
  if (line == nullptr || fields == nullptr || max_fields == 0) return 0;

  size_t field_count = 1;
  fields[0] = line;
  for (char *cursor = line; *cursor != '\0'; ++cursor) {
    if (*cursor == ',') {
      *cursor = '\0';
      if (field_count < max_fields) fields[field_count++] = cursor + 1;
    }
  }
  return field_count;
}

bool nmea_coordinate(const char *value, char direction, double &coordinate) {
  if (value == nullptr || value[0] == '\0') return false;

  char *end = nullptr;
  const double raw = strtod(value, &end);
  if (end == value || *end != '\0' || !isfinite(raw)) return false;

  const int degrees = static_cast<int>(raw / 100.0);
  const double minutes = raw - degrees * 100.0;
  if (minutes < 0.0 || minutes >= 60.0) return false;

  coordinate = degrees + minutes / 60.0;
  if (direction == 'S' || direction == 'W') {
    coordinate = -coordinate;
  } else if (direction != 'N' && direction != 'E') {
    return false;
  }

  const double limit = (direction == 'N' || direction == 'S') ? 90.0 : 180.0;
  return fabs(coordinate) <= limit;
}

bool parse_gga(char *line, GPSData &parsed) {
  if (line == nullptr || strlen(line) < 7 || line[0] != '$' ||
      strncmp(line + 3, "GGA,", 4) != 0) {
    return false;
  }

  char *fields[15]{};
  const size_t field_count = split_nmea_fields(line, fields, 15);
  if (field_count < 10) return false;

  parsed = {};
  char *satellites_end = nullptr;
  const long satellites_used = strtol(fields[7], &satellites_end, 10);
  if (fields[7][0] == '\0' || satellites_end == fields[7] ||
      *satellites_end != '\0' || satellites_used < 0 || satellites_used > 99) {
    return false;
  }
  parsed.satellites_used = static_cast<uint8_t>(satellites_used);
  parsed.satellites_used_valid = true;

  if (fields[6][0] == '\0' || strtol(fields[6], nullptr, 10) == 0) {
    return true;
  }

  char latitude_direction = '\0';
  char longitude_direction = '\0';
  if (fields[3][0] != '\0') latitude_direction = fields[3][0];
  if (fields[5][0] != '\0') longitude_direction = fields[5][0];

  char *altitude_end = nullptr;
  const double altitude = strtod(fields[9], &altitude_end);
  if (altitude_end == fields[9] || *altitude_end != '\0' || !isfinite(altitude)) {
    return false;
  }

  if (!nmea_coordinate(fields[2], latitude_direction, parsed.latitude) ||
      !nmea_coordinate(fields[4], longitude_direction, parsed.longitude)) {
    return false;
  }

  parsed.valid = true;
  parsed.altitude = altitude;
  return true;
}

bool parse_gsv(char *line, uint8_t &satellites_in_view) {
  if (line == nullptr || strlen(line) < 7 || line[0] != '$' ||
      strncmp(line + 3, "GSV,", 4) != 0) {
    return false;
  }

  char *fields[4]{};
  if (split_nmea_fields(line, fields, 4) < 4) return false;

  char *satellites_end = nullptr;
  const long satellites = strtol(fields[3], &satellites_end, 10);
  if (satellites_end == fields[3] || *satellites_end != '\0' ||
      satellites < 0 || satellites > 99) {
    return false;
  }

  satellites_in_view = static_cast<uint8_t>(satellites);
  return true;
}

void update_gga_data(const GPSData &updated) {
  portENTER_CRITICAL(&gps_mux);
  gps_data.valid = updated.valid;
  gps_data.latitude = updated.latitude;
  gps_data.longitude = updated.longitude;
  gps_data.altitude = updated.altitude;
  gps_data.satellites_used = updated.satellites_used;
  gps_data.satellites_used_valid = updated.satellites_used_valid;
  portEXIT_CRITICAL(&gps_mux);
}

void update_satellites_in_view(uint8_t satellites) {
  portENTER_CRITICAL(&gps_mux);
  gps_data.satellites_in_view = satellites;
  gps_data.satellites_in_view_valid = true;
  portEXIT_CRITICAL(&gps_mux);
}

}

void gps_init() {
  GPS_Serial.begin(9600, SERIAL_8N1, gps_rx, gps_tx);
}

GPSData gps_get_data() {
  GPSData current;
  portENTER_CRITICAL(&gps_mux);
  current = gps_data;
  portEXIT_CRITICAL(&gps_mux);
  return current;
}

String gps_lora_json() {
  const GPSData current = gps_get_data();
  if (!current.valid && !current.satellites_in_view_valid &&
      !current.satellites_used_valid) {
    return "";
  }

  String json;
  json.reserve(128);
  json = "{\"lat\":";
  if (current.valid) json += String(current.latitude, 6);
  else json += "null";
  json += ",\"lon\":";
  if (current.valid) json += String(current.longitude, 6);
  else json += "null";
  json += ",\"alt\":";
  if (current.valid) json += String(current.altitude, 1);
  else json += "null";
  json += ",\"satellites_in_view\":";
  if (current.satellites_in_view_valid) json += String(current.satellites_in_view);
  else json += "null";
  json += ",\"satellites_used\":";
  if (current.satellites_used_valid) json += String(current.satellites_used);
  else json += "null";
  json += "}";
  return json;
}

void gps_task(void *pvParameters) {
  char line[128];
  size_t line_length = 0;
  bool dropping_line = false;

  for (;;) {
    while (GPS_Serial.available() > 0) {
      const char c = static_cast<char>(GPS_Serial.read());
      if (c == '\n') {
        if (!dropping_line && line_length > 0) {
          line[line_length] = '\0';
          GPSData parsed{};
          if (parse_gga(line, parsed)) {
            update_gga_data(parsed);
          } else {
            uint8_t satellites_in_view = 0;
            if (parse_gsv(line, satellites_in_view)) {
              update_satellites_in_view(satellites_in_view);
            }
          }
        }
        line_length = 0;
        dropping_line = false;
      } else if (c != '\r' && !dropping_line) {
        if (line_length < sizeof(line) - 1) {
          line[line_length++] = c;
        } else {
          dropping_line = true;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}