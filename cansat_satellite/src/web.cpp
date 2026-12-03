#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include "Module.h"

String local_readings_json() {
  SensorData sensors{};
  uint16_t light = 0;
  const bool hasSensors = sensor_queue != nullptr &&
      xQueuePeek(sensor_queue, &sensors, 0) == pdPASS;
  const bool hasLight = light_queue != nullptr &&
      xQueuePeek(light_queue, &light, 0) == pdPASS;

  String json;
  json.reserve(96);
  json = "{\"pressure\":";
  if (hasSensors) json += String(sensors.hpa, 2);
  else json += "null";
  json += ",\"temperature\":";
  if (hasSensors) json += String(sensors.temp, 2);
  else json += "null";
  json += ",\"humidity\":";
  if (hasSensors) json += String(sensors.humi, 2);
  else json += "null";
  json += ",\"light\":";
  if (hasLight) json += String(light);
  else json += "null";
  json += "}";
  return json;
}

namespace {

WebServer server(web_port);
WiFiServer event_server(web_port + 1);

struct EventStreamClient {
  WiFiClient client;
  String sensor;
  String gps;
  String imu;
  String event;
  uint32_t last_heartbeat_ms = 0;
};

constexpr size_t max_event_clients = 3;
EventStreamClient event_clients[max_event_clients];

String local_gps_json() {
  const GPSData gps = gps_get_data();
  String json;
  json.reserve(160);
  json = "{\"gps_valid\":";
  json += gps.valid ? "true" : "false";
  json += ",\"latitude\":";
  if (gps.valid) json += String(gps.latitude, 6);
  else json += "null";
  json += ",\"longitude\":";
  if (gps.valid) json += String(gps.longitude, 6);
  else json += "null";
  json += ",\"altitude\":";
  if (gps.valid) json += String(gps.altitude, 1);
  else json += "null";
  json += ",\"satellites_in_view\":";
  if (gps.satellites_in_view_valid) json += String(gps.satellites_in_view);
  else json += "null";
  json += ",\"satellites_used\":";
  if (gps.satellites_used_valid) json += String(gps.satellites_used);
  else json += "null";
  json += "}";
  return json;
}

String local_imu_json() {
  const IMUData imu = imu_get_data();
  String json;
  json.reserve(128);
  json = "{\"roll\":";
  if (imu.valid) json += String(imu.roll, 1);
  else json += "null";
  json += ",\"pitch\":";
  if (imu.valid) json += String(imu.pitch, 1);
  else json += "null";
  json += ",\"yaw\":";
  if (imu.valid) json += String(imu.yaw, 1);
  else json += "null";
  json += ",\"ax\":";
  if (imu.valid) json += String(imu.acceleration_x, 2);
  else json += "null";
  json += ",\"ay\":";
  if (imu.valid) json += String(imu.acceleration_y, 2);
  else json += "null";
  json += ",\"az\":";
  if (imu.valid) json += String(imu.acceleration_z, 2);
  else json += "null";
  json += "}";
  return json;
}

String local_event_json() {
  const IMUEvent event = imu_get_event();
  String json;
  json.reserve(128);
  json = "{\"event_id\":";
  json += String(event.id);
  json += ",\"event_acceleration\":";
  if (event.id > 0) json += String(event.acceleration, 2);
  else json += "null";
  json += ",\"event_complete\":";
  json += event.capture_complete ? "true" : "false";
  json += ",\"event_saved\":";
  json += event.saved ? "true" : "false";
  json += ",\"event_file\":\"";
  json += event.file_name;
  json += "\"}";
  return json;
}

String local_web_readings_json() {
  String json = local_readings_json();
  json.remove(json.length() - 1);
  const String gps = local_gps_json();
  const String imu = local_imu_json();
  const String event = local_event_json();
  json += ",";
  json += gps.substring(1, gps.length() - 1);
  json += ",";
  json += imu.substring(1, imu.length() - 1);
  json += ",";
  json += event.substring(1, event.length() - 1);
  json += "}";
  return json;
}

bool send_event_frame(WiFiClient &client, const String &payload) {
  String frame;
  frame.reserve(payload.length() + 16);
  frame = String(static_cast<unsigned long>(payload.length()), HEX);
  frame += "\r\n";
  frame += payload;
  frame += "\r\n";
  return client.print(frame) == frame.length();
}

bool send_event(WiFiClient &client, const char *name, const String &data) {
  String payload;
  payload.reserve(data.length() + 24);
  payload = "event: ";
  payload += name;
  payload += "\ndata: ";
  payload += data;
  payload += "\n\n";
  return send_event_frame(client, payload);
}

bool send_if_changed(EventStreamClient &stream, const char *name,
                     const String &data, String &previous) {
  if (data == previous) return true;
  if (!send_event(stream.client, name, data)) return false;
  previous = data;
  return true;
}

void accept_event_client() {
  WiFiClient incoming = event_server.accept();
  if (!incoming) return;

  incoming.setTimeout(100);
  const String request = incoming.readStringUntil('\n');
  bool headers_complete = false;
  for (int i = 0; i < 20 && incoming.connected(); ++i) {
    const String header = incoming.readStringUntil('\n');
    if (header.length() == 0 || header == "\r") {
      headers_complete = true;
      break;
    }
  }
  if (!request.startsWith("GET /events ") || !headers_complete) {
    incoming.print("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
    incoming.stop();
    return;
  }

  EventStreamClient *slot = nullptr;
  for (EventStreamClient &stream : event_clients) {
    if (!stream.client || !stream.client.connected()) {
      slot = &stream;
      break;
    }
  }
  if (slot == nullptr) {
    incoming.print("HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
    incoming.stop();
    return;
  }

  incoming.print(
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: text/event-stream\r\n"
      "Cache-Control: no-cache\r\n"
      "Access-Control-Allow-Origin: *\r\n"
      "Transfer-Encoding: chunked\r\n"
      "Connection: keep-alive\r\n\r\n");
  slot->client = incoming;
  slot->sensor = "";
  slot->gps = "";
  slot->imu = "";
  slot->event = "";
  slot->last_heartbeat_ms = millis();
}

void update_event_clients() {
  static uint32_t last_update_ms = 0;
  const uint32_t now = millis();
  if (now - last_update_ms < 100) return;
  last_update_ms = now;

  const String sensor = local_readings_json();
  const String gps = local_gps_json();
  const String imu = local_imu_json();
  const String event = local_event_json();
  for (EventStreamClient &stream : event_clients) {
    if (!stream.client || !stream.client.connected()) {
      stream.client.stop();
      continue;
    }
    if (!send_if_changed(stream, "sensor", sensor, stream.sensor) ||
        !send_if_changed(stream, "gps", gps, stream.gps) ||
        !send_if_changed(stream, "imu", imu, stream.imu) ||
        !send_if_changed(stream, "event", event, stream.event)) {
      Serial.println("Sensor event stream write failed.");
      stream.client.stop();
      continue;
    }
    if (now - stream.last_heartbeat_ms >= 15000) {
      if (!send_event_frame(stream.client, ": keepalive\n\n")) {
        Serial.println("Sensor event stream heartbeat failed.");
        stream.client.stop();
        continue;
      }
      stream.last_heartbeat_ms = now;
    }
  }
}

const char index_html[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="zh-Hant">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>環境感測器</title>
  <style>
    body { font-family: system-ui, sans-serif; margin: 0; padding: 2rem; background: #f1f5f9; color: #0f172a; }
    main { max-width: 760px; margin: auto; }
    h1 { margin-top: 0; }
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 1rem; }
    .card { padding: 1.25rem; border-radius: 12px; background: white; box-shadow: 0 2px 8px #0f172a14; }
    .label { color: #475569; }
    .value { margin-top: .5rem; font-size: 2rem; font-weight: 650; }
    .gps-value { margin-top: .5rem; font-size: 1.25rem; font-weight: 600; }
    .status { color: #475569; }
    #map-frame { display: block; width: 100%; height: 400px; margin-top: 1rem; border: 0; border-radius: 12px; background: #1e293b; }
    .alert { padding: .75rem 1rem; border-radius: 8px; background: #fef3c7; color: #92400e; }
    .camera { margin-top: 2rem; }
    .camera img { display: block; width: 100%; max-width: 640px; min-height: 180px; margin-top: 1rem; object-fit: contain; background: #1e293b; border-radius: 12px; }
    button { padding: .75rem 1rem; border: 0; border-radius: 8px; background: #2563eb; color: white; font-size: 1rem; cursor: pointer; }
    button:disabled { opacity: .6; cursor: wait; }
  </style>
</head>
<body>
  <main>
    <h1>環境感測器</h1>
    <p id="status">正在讀取資料…</p>
    <section class="grid">
      <article class="card"><div class="label">氣壓</div><div class="value"><span id="pressure">--</span> <small>hPa</small></div></article>
      <article class="card"><div class="label">溫度</div><div class="value"><span id="temperature">--</span> <small>°C</small></div></article>
      <article class="card"><div class="label">濕度</div><div class="value"><span id="humidity">--</span> <small>%</small></div></article>
      <article class="card"><div class="label">亮度</div><div class="value"><span id="light">--</span> <small>ADC</small></div></article>
    </section>
    <h2>GPS 位置</h2>
    <section class="grid">
      <article class="card"><div class="label">緯度</div><div class="gps-value"><span id="latitude">--</span>°</div></article>
      <article class="card"><div class="label">經度</div><div class="gps-value"><span id="longitude">--</span>°</div></article>
      <article class="card"><div class="label">高度</div><div class="gps-value"><span id="altitude">--</span> m</div></article>
      <article class="card"><div class="label">定位衛星／收到衛星</div><div class="gps-value"><span id="satellites-summary">--/--</span></div></article>
    </section>
    <p id="map-status" class="status">等待 GPS 定位後顯示地圖…</p>
    <iframe id="map-frame" title="Google 地圖：目前位置" loading="lazy"></iframe>
    <h2>六軸感測器</h2>
    <p class="status">Yaw 為相對角度；加速度已扣除重力，速度與位移未積分。</p>
    <section class="grid">
      <article class="card"><div class="label">Roll</div><div class="gps-value"><span id="imu-roll">--</span>°</div></article>
      <article class="card"><div class="label">Pitch</div><div class="gps-value"><span id="imu-pitch">--</span>°</div></article>
      <article class="card"><div class="label">Yaw（相對）</div><div class="gps-value"><span id="imu-yaw">--</span>°</div></article>
      <article class="card"><div class="label">加速度 X</div><div class="gps-value"><span id="imu-ax">--</span> m/s²</div></article>
      <article class="card"><div class="label">加速度 Y</div><div class="gps-value"><span id="imu-ay">--</span> m/s²</div></article>
      <article class="card"><div class="label">加速度 Z</div><div class="gps-value"><span id="imu-az">--</span> m/s²</div></article>
    </section>
    <p id="imu-event" class="alert" role="status" aria-live="polite">尚未觸發加速度警報（超限活動達設定時間後拍照，之後依設定間隔重拍；短暫低於門檻不會重置）</p>
    <section class="camera">
      <h2>相機預覽</h2>
      <p id="camera-status" class="status">每 10 秒更新預覽</p>
      <button id="capture-button" type="button">拍照並存入 SD 卡</button>
      <img id="camera-image" alt="尚無相機影像">
    </section>
  </main>
  <script>
    const show = (id, value, digits = 1) => {
      document.getElementById(id).textContent =
        value === null ? '--' : Number(value).toFixed(digits);
    };

    const status = document.getElementById('status');
    const readings = new EventSource('http://' + location.hostname + ':81/events');

    function onReading(name, update) {
      readings.addEventListener(name, message => {
        try {
          update(JSON.parse(message.data));
          status.textContent = '即時更新 · 最後收到：' + new Date().toLocaleTimeString();
        } catch (error) {
          status.textContent = '資料解析失敗，等待下一筆更新。';
        }
      });
    }

    readings.onopen = () => {
      status.textContent = '即時資料連線已建立';
    };
    readings.onerror = () => {
      status.textContent = '即時資料連線中斷，正在重新連線…';
    };

    onReading('sensor', data => {
      show('pressure', data.pressure, 2);
      show('temperature', data.temperature, 1);
      show('humidity', data.humidity, 1);
      show('light', data.light, 0);
    });
    const mapFrame = document.getElementById('map-frame');
    const mapStatus = document.getElementById('map-status');
    let lastLat = null;
    let lastLon = null;

    function updateMap(lat, lon) {
      if (lat === null || lon === null) {
        mapStatus.textContent = lastLat === null ?
          '等待 GPS 定位後顯示地圖…' : 'GPS 訊號中斷，地圖停留在上次的位置。';
        return;
      }
      mapStatus.textContent = '地圖顯示目前位置（移動約 10 公尺以上才更新）';
      // 移動超過 0.0001 度才重新載入，避免定位飄移使地圖一直閃爍
      if (lastLat === null ||
          Math.abs(lat - lastLat) > 0.0001 || Math.abs(lon - lastLon) > 0.0001) {
        mapFrame.src = `https://maps.google.com/maps?q=${lat},${lon}&z=16&output=embed`;
        lastLat = lat;
        lastLon = lon;
      }
    }

    onReading('gps', data => {
      show('latitude', data.latitude, 6);
      show('longitude', data.longitude, 6);
      show('altitude', data.altitude, 1);
      const satellitesUsed = data.satellites_used ?? '--';
      const satellitesInView = data.satellites_in_view ?? '--';
      document.getElementById('satellites-summary').textContent =
        satellitesUsed + '/' + satellitesInView;
      updateMap(data.latitude, data.longitude);
    });
    onReading('imu', data => {
      show('imu-roll', data.roll, 1);
      show('imu-pitch', data.pitch, 1);
      show('imu-yaw', data.yaw, 1);
      show('imu-ax', data.ax, 2);
      show('imu-ay', data.ay, 2);
      show('imu-az', data.az, 2);
    });
    onReading('event', data => {
      if (data.event_id > 0) {
        const captureStatus = !data.event_complete ? '正在拍照並存入 SD 卡…' :
          data.event_saved ? '已存入 SD 卡：' + data.event_file : '拍照或 SD 卡存檔失敗';
        document.getElementById('imu-event').textContent =
          '加速度超限事件 #' + data.event_id + '（' +
          Number(data.event_acceleration).toFixed(2) + ' m/s²）— ' + captureStatus;
      }
    });

    const photo = document.getElementById('camera-image');
    const cameraStatus = document.getElementById('camera-status');

    function updatePreview() {
      const oldObjectUrl = photo.dataset.objectUrl;
      photo.onload = () => {
        if (oldObjectUrl) URL.revokeObjectURL(oldObjectUrl);
        delete photo.dataset.objectUrl;
        cameraStatus.textContent = '預覽更新：' + new Date().toLocaleTimeString();
      };
      photo.onerror = () => {
        cameraStatus.textContent = '預覽讀取失敗，將自動重試。';
      };
      photo.src = '/preview?t=' + Date.now();
    }

    async function capturePhoto() {
      const button = document.getElementById('capture-button');
      button.disabled = true;
      cameraStatus.textContent = '正在拍照並存入 SD 卡…';
      try {
        const response = await fetch('/capture?t=' + Date.now(), { cache: 'no-store' });
        if (!response.ok) throw new Error(await response.text());

        const imageUrl = URL.createObjectURL(await response.blob());
        const oldObjectUrl = photo.dataset.objectUrl;
        photo.onload = () => {
          if (oldObjectUrl) URL.revokeObjectURL(oldObjectUrl);
          photo.dataset.objectUrl = imageUrl;
          cameraStatus.textContent = '已存入 SD 卡：' +
            (response.headers.get('X-SD-File') || '完成');
        };
        photo.onerror = () => {
          URL.revokeObjectURL(imageUrl);
          cameraStatus.textContent = '照片已儲存，但無法顯示影像。';
        };
        photo.src = imageUrl;
      } catch (error) {
        cameraStatus.textContent = '拍照或 SD 卡存檔失敗：' + error.message;
      } finally {
        button.disabled = false;
      }
    }

    updatePreview();
    setInterval(updatePreview, 10000);
    document.getElementById('capture-button').addEventListener('click', capturePhoto);
  </script>
</body>
</html>
)rawliteral";

void handleSensorReadings() {
  server.send(200, "application/json", local_readings_json());
}

void handleGpsReadings() {
  server.send(200, "application/json", local_gps_json());
}

void handleImuReadings() {
  server.send(200, "application/json", local_imu_json());
}

void handleEventReadings() {
  server.send(200, "application/json", local_event_json());
}

void handleReadings() {
  server.send(200, "application/json", local_web_readings_json());
}

void sendCameraImage(bool saveToSd) {
  uint8_t *jpg_buf = nullptr;
  const int jpg_len = cam_capture(&jpg_buf);
  if (jpg_len <= 0 || jpg_buf == nullptr) {
    cam_release(jpg_buf);
    server.send(500, "text/plain", "Camera capture failed");
    return;
  }

  String file_name;
  if (saveToSd && !sd_save_buffer(jpg_buf, static_cast<size_t>(jpg_len), file_name)) {
    cam_release(jpg_buf);
    server.send(503, "text/plain", "SD card save failed");
    return;
  }

  if (saveToSd) server.sendHeader("X-SD-File", file_name);
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(static_cast<size_t>(jpg_len));
  server.send(200, "image/jpeg", "");
  const size_t sent = server.client().write(jpg_buf, static_cast<size_t>(jpg_len));
  if (sent != static_cast<size_t>(jpg_len)) {
    Serial.println("Camera image response was incomplete.");
  }
  cam_release(jpg_buf);
}

void handlePreview() {
  sendCameraImage(false);
}

void handleCapture() {
  sendCameraImage(true);
}

}

void web_task(void *pvParameters) {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", index_html);
  });
  server.on("/data/sensor", HTTP_GET, handleSensorReadings);
  server.on("/data/gps", HTTP_GET, handleGpsReadings);
  server.on("/data/imu", HTTP_GET, handleImuReadings);
  server.on("/data/event", HTTP_GET, handleEventReadings);
  server.on("/data", HTTP_GET, handleReadings);
  server.on("/preview", HTTP_GET, handlePreview);
  server.on("/capture", HTTP_GET, handleCapture);
  server.begin();
  event_server.begin();

  for (;;) {
    server.handleClient();
    accept_event_client();
    update_event_clients();
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}