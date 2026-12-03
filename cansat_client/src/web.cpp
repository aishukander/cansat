#include <Arduino.h>
#include <WebServer.h>
#include <esp_system.h>
#include "Module.h"

//  這些資料只有 web_task 會讀寫，所以不需要鎖
namespace {

const int log_size = 10;

WebServer server(web_port);

struct Record {
  String json;
  uint32_t updated_ms = 0;
};
Record sensor_record, gps_record, imu_record, event_record, remote_capture_record;
uint32_t next_capture_request_id = 1;
uint32_t active_capture_request_id = 0;
uint32_t next_capture_retry_ms = 0;

constexpr uint32_t capture_retry_interval_ms = 3000;

String recent[log_size];
int recent_next = 0;

const char index_html[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>LoRa 地面站</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;padding:16px;background:#f1f5f9;color:#0f172a}
main{max-width:640px;margin:auto}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:8px}
.card{background:white;border-radius:10px;padding:12px}
.value{font-size:1.4rem;font-weight:600;margin-top:4px;overflow-wrap:anywhere}
button{padding:10px 14px;border:0;border-radius:8px;background:#2563eb;color:#fff;font-size:1rem}
button:disabled{opacity:.6}
#map-frame{display:block;width:100%;height:400px;border:0;border-radius:10px;background:#1e293b}
</style>
</head>
<body>
<main>
<h1>LoRa 地面站</h1>
<p id="status">連線中…</p>
<p class="card">LoRa 接收：<span id="rx">--</span></p>
<h2>感測資料 <small id="sensor-age"></small></h2>
<div class="grid">
<div class="card">氣壓 (hPa)<div class="value" id="pressure">--</div></div>
<div class="card">溫度 (°C)<div class="value" id="temperature">--</div></div>
<div class="card">濕度 (%)<div class="value" id="humidity">--</div></div>
<div class="card">亮度 (ADC)<div class="value" id="light">--</div></div>
</div>
<h2>GPS <small id="gps-age"></small></h2>
<div class="grid">
<div class="card">緯度<div class="value" id="lat">--</div></div>
<div class="card">經度<div class="value" id="lon">--</div></div>
<div class="card">高度 (m)<div class="value" id="alt">--</div></div>
<div class="card">定位衛星／收到衛星<div class="value" id="sats">--/--</div></div>
</div>
<p id="map-status">等待 GPS 定位後顯示地圖…</p>
<iframe id="map-frame" title="Google 地圖：satellite 位置" loading="lazy"></iframe>
<h2>六軸感測器 <small id="imu-age"></small></h2>
<div class="grid">
<div class="card">Roll (°)<div class="value" id="roll">--</div></div>
<div class="card">Pitch (°)<div class="value" id="pitch">--</div></div>
<div class="card">Yaw (°)<div class="value" id="yaw">--</div></div>
<div class="card">加速度 X (m/s²)<div class="value" id="ax">--</div></div>
<div class="card">加速度 Y (m/s²)<div class="value" id="ay">--</div></div>
<div class="card">加速度 Z (m/s²)<div class="value" id="az">--</div></div>
</div>
<h2>IMU 警報</h2>
<p class="card" id="imu-event" role="status" aria-live="polite">尚未收到加速度超限事件</p>
<h2>遠端拍照</h2>
<button id="capture-button" type="button">要求 satellite 拍照並存入 SD 卡</button>
<p class="card" id="capture-status" role="status" aria-live="polite">尚未要求拍照</p>
<h2>最近收到的資料</h2>
<pre class="card" id="log" style="white-space:pre-wrap;overflow-wrap:anywhere">--</pre>
</main>
<script>
const $ = id => document.getElementById(id);
const put = (id, v) => $(id).textContent = v ?? '--';
const parse = s => { try { return JSON.parse(s); } catch (e) { return null; } };
const age = s => s < 0 ? '' : s + ' 秒前';
const captureButton = $('capture-button');
let pendingCaptureId = null;
let activeCaptureAttempt = 0;
let captureTimeoutId = null;

function finishCaptureAttempt() {
  activeCaptureAttempt = 0;
  if (captureTimeoutId !== null) {
    clearTimeout(captureTimeoutId);
    captureTimeoutId = null;
  }
  pendingCaptureId = null;
  captureButton.disabled = false;
}

function updateRemoteCapture(line) {
  const result = parse(line);
  if (!result || result.id !== pendingCaptureId) return;

  if (result.status === 'accepted') {
    $('capture-status').textContent =
      'satellite 已接受拍照指令，正在拍攝並存檔…';
    return;
  }

  finishCaptureAttempt();
  if (result.status === 'no_ack') {
    $('capture-status').textContent =
      '未收到 satellite 確認，請檢查 LoRa 連線、接線與模組設定後重試';
    return;
  }
  $('capture-status').textContent = result.saved
    ? '拍照完成，已存入 satellite SD 卡：' + result.file
    : 'satellite 拍照失敗或無法存入 SD 卡';
}

async function requestRemoteCapture() {
  if (captureButton.disabled) return;
  const attempt = ++activeCaptureAttempt;
  captureButton.disabled = true;
  $('capture-status').textContent = '正在傳送拍照指令…';
  try {
    const response = await fetch('/capture', {
      method: 'POST',
      cache: 'no-store'
    });
    if (!response.ok) throw new Error(await response.text());
    const result = await response.json();
    if (activeCaptureAttempt !== attempt) return;
    if (!Number.isSafeInteger(result.timeout_ms) || result.timeout_ms <= 0) {
      throw new Error('無效的拍照逾時設定');
    }
    pendingCaptureId = result.id;
    $('capture-status').textContent =
      '指令 #' + result.id + ' 已送出，等待 satellite 拍照回報…';
    captureTimeoutId = setTimeout(() => {
      if (activeCaptureAttempt !== attempt) return;
      activeCaptureAttempt = 0;
      pendingCaptureId = null;
      captureTimeoutId = null;
      captureButton.disabled = false;
      $('capture-status').textContent =
        '拍照逾時：' + Math.ceil(result.timeout_ms / 1000) +
        ' 秒內未收到完成回報，請確認 satellite 與 LoRa 連線後重試';
    }, result.timeout_ms);
  } catch (e) {
    if (activeCaptureAttempt !== attempt) return;
    finishCaptureAttempt();
    $('capture-status').textContent = '拍照指令傳送失敗：' + e.message;
  }
}

let lastLat = null;
let lastLon = null;

function updateMap(lat, lon) {
  if (!Number.isFinite(lat) || !Number.isFinite(lon) || (lat === 0 && lon === 0)) {
    $('map-status').textContent = lastLat === null
      ? '等待 GPS 定位後顯示地圖…' : 'satellite 目前沒有定位，地圖停留在上次的位置';
    return;
  }
  $('map-status').textContent = '地圖顯示最後收到的 satellite 位置';
  // 移動超過 0.0001 度（約 10 公尺）才重新載入地圖
  if (lastLat === null ||
      Math.abs(lat - lastLat) > 0.0001 || Math.abs(lon - lastLon) > 0.0001) {
    $('map-frame').src = `https://maps.google.com/maps?q=${lat},${lon}&z=16&output=embed`;
    lastLat = lat;
    lastLon = lon;
  }
}

async function update() {
  try {
    const r = await fetch('/data', { cache: 'no-store' });
    if (!r.ok) throw new Error();
    const reader = r.body.getReader();
    const decoder = new TextDecoder();
    let buffer = '';
    let lineIndex = 0;
    const log = [];

    function updateLine(line) {
      if (lineIndex === 0) {
        const s = parse(line);
        if (s) for (const k of ['pressure', 'temperature', 'humidity', 'light']) put(k, s[k]);
      } else if (lineIndex === 1) {
        const g = parse(line);
        if (g) {
          for (const k of ['lat', 'lon', 'alt']) put(k, g[k]);
          $('sats').textContent = (g.satellites_used ?? '--') + '/' + (g.satellites_in_view ?? '--');
          updateMap(g.lat, g.lon);
        }
      } else if (lineIndex === 2) {
        const m = parse(line);
        if (m) for (const k of ['roll', 'pitch', 'yaw', 'ax', 'ay', 'az']) put(k, m[k]);
      } else if (lineIndex === 3) {
        const e = parse(line);
        if (e) {
          $('imu-event').textContent = '加速度超限事件 #' + e.id + '（' +
            Number(e.acceleration).toFixed(2) + ' m/s²）— ' +
            (e.saved ? '照片已存入 SD 卡：' + e.file : '照片未能存入 SD 卡');
        }
      } else if (lineIndex === 4) {
        updateRemoteCapture(line);
      } else if (lineIndex === 5) {
        const [sensorAge, gpsAge, imuAge, bytes] = line.split(' ').map(Number);
        $('rx').textContent = bytes + ' bytes';
        $('sensor-age').textContent = age(sensorAge);
        $('gps-age').textContent = age(gpsAge);
        $('imu-age').textContent = age(imuAge);
      } else if (line) {
        log.push(line);
        $('log').textContent = log.join('\n') || '--';
      }
      lineIndex++;
    }

    while (true) {
      const { value, done } = await reader.read();
      buffer += decoder.decode(value || new Uint8Array(), { stream: !done });
      const lines = buffer.split('\n');
      buffer = lines.pop();
      for (const line of lines) updateLine(line);
      if (done) {
        if (buffer) updateLine(buffer);
        break;
      }
    }
    $('status').textContent = '最後更新：' + new Date().toLocaleTimeString();
  } catch (e) {
    $('status').textContent = '讀取失敗，自動重試中';
  }
  setTimeout(update, 500);
}
update();
captureButton.addEventListener('click', requestRemoteCapture);
</script>
</body>
</html>
)rawliteral";

bool store_json(Record &record, const String &line, const char *start) {
  const int at = line.indexOf(start);
  if (at < 0 || !line.endsWith("}")) return false;
  record.json = line.substring(at);
  record.updated_ms = millis();
  return true;
}

void process_line(const String &line) {
  if (line.indexOf("IMG,") >= 0) return;

  recent[recent_next] = line;
  recent_next = (recent_next + 1) % log_size;

  if (store_json(sensor_record, line, "{\"pressure\"")) return;
  if (store_json(gps_record, line, "{\"lat\"")) return;
  if (store_json(event_record, line, "{\"event\":\"accel_limit\"")) return;
  if (line.indexOf("{\"event\":\"remote_capture\"") >= 0) {
    const String expected_id = "\"id\":" + String(active_capture_request_id);
    if (active_capture_request_id != 0 && line.indexOf(expected_id) >= 0) {
      if (line.indexOf("\"saved\":") >= 0) {
        active_capture_request_id = 0;
      }
    }
    store_json(remote_capture_record, line, "{\"event\":\"remote_capture\"");
    return;
  }
  store_json(imu_record, line, "{\"roll\"");
}

long age_of(const Record &record) {
  if (record.json.length() == 0) return -1;
  return (long)((millis() - record.updated_ms) / 1000);
}

//  回應格式 (一行一項)：感測、GPS、六軸、IMU 警報、遠端拍照、狀態、最近收到的資料
void handle_data() {
  String body;
  body.reserve(2048);
  body += sensor_record.json + "\n";
  body += gps_record.json + "\n";
  body += imu_record.json + "\n";
  body += event_record.json + "\n";
  body += remote_capture_record.json + "\n";
  body += String(age_of(sensor_record)) + " " + String(age_of(gps_record)) + " " +
          String(age_of(imu_record)) + " " + String(lora_rx_bytes) + "\n";
  for (int i = 0; i < log_size; i++) {  //  由舊到新
    body += recent[(recent_next + i) % log_size] + "\n";
  }
  server.send(200, "text/plain; charset=utf-8", body);
}

void handle_remote_capture() {
  const uint32_t request_id = next_capture_request_id++;
  if (next_capture_request_id == 0) next_capture_request_id = 1;
  active_capture_request_id = request_id;
  if (!lora_send_capture_command(request_id)) {
    active_capture_request_id = 0;
    server.send(503, "text/plain", "Failed to send capture command over LoRa");
    return;
  }
  next_capture_retry_ms = millis() + capture_retry_interval_ms;

  server.sendHeader("Cache-Control", "no-store");
  String response;
  response.reserve(24);
  response = "{\"id\":";
  response += String(request_id);
  response += ",\"timeout_ms\":";
  response += String(remote_capture_timeout_ms);
  response += "}";
  server.send(202, "application/json", response);
}

}

void web_task(void *pvParameters) {
  next_capture_request_id = esp_random();
  if (next_capture_request_id == 0) next_capture_request_id = 1;

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", index_html);
  });
  server.on("/data", HTTP_GET, handle_data);
  server.on("/capture", HTTP_POST, handle_remote_capture);
  server.begin();

  for (;;) {
    String *data = nullptr;
    while (xQueueReceive(lora_rx_queue, &data, 0) == pdPASS) {
      process_line(*data);
      delete data;
    }
    if (active_capture_request_id != 0 &&
        static_cast<int32_t>(millis() - next_capture_retry_ms) >= 0) {
      if (!lora_send_capture_command(active_capture_request_id)) {
        Serial.println("Failed to retry remote capture command over LoRa.");
      }
      next_capture_retry_ms = millis() + capture_retry_interval_ms;
    }
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
