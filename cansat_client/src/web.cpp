#include <Arduino.h>
#include <WebServer.h>
#include "Module.h"

//  這些資料只有 web_task 會讀寫，所以不需要鎖
namespace {

const int img_w = 80;
const int img_h = 60;
const int log_size = 10;

WebServer server(web_port);

struct Record {
  String json;
  uint32_t updated_ms = 0;
};
Record sensor_record, gps_record, imu_record, event_record;

char pixels[img_w * img_h + 1];  //  '0' 黑、'1' 白、'x' 尚未收到
int image_id = -1;
int last_row = -1;
int rows_received = 0;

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
canvas{width:100%;image-rendering:pixelated;border-radius:8px;background:#94a3b8}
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
<h2>圖片</h2>
<p id="image-info">尚未收到圖片</p>
<canvas id="image" width="80" height="60"></canvas>
<h2>最近收到的資料</h2>
<pre class="card" id="log" style="white-space:pre-wrap;overflow-wrap:anywhere">--</pre>
</main>
<script>
const $ = id => document.getElementById(id);
const put = (id, v) => $(id).textContent = v ?? '--';
const parse = s => { try { return JSON.parse(s); } catch (e) { return null; } };
const age = s => s < 0 ? '' : s + ' 秒前';

async function update() {
  try {
    const r = await fetch('/data', { cache: 'no-store' });
    if (!r.ok) throw new Error();
    const [sensor, gps, imu, event, meta, px, ...log] = (await r.text()).split('\n');
    const [id, rows, sensorAge, gpsAge, imuAge, bytes] = meta.split(' ').map(Number);
    $('rx').textContent = bytes + ' bytes';
    $('log').textContent = log.filter(Boolean).join('\n') || '--';
    const m = parse(imu);
    if (m) for (const k of ['roll', 'pitch', 'yaw', 'ax', 'ay', 'az']) put(k, m[k]);
    const e = parse(event);
    if (e) {
      $('imu-event').textContent = '加速度超限事件 #' + e.id + '（' +
        Number(e.acceleration).toFixed(2) + ' m/s²）— ' +
        (e.saved ? '照片已存入 SD 卡：' + e.file : '照片未能存入 SD 卡');
    }
    $('imu-age').textContent = age(imuAge);
    const s = parse(sensor);
    if (s) for (const k of ['pressure', 'temperature', 'humidity', 'light']) put(k, s[k]);
    const g = parse(gps);
    if (g) {
      for (const k of ['lat', 'lon', 'alt']) put(k, g[k]);
      $('sats').textContent = (g.satellites_used ?? '--') + '/' + (g.satellites_in_view ?? '--');
    }
    $('sensor-age').textContent = age(sensorAge);
    $('gps-age').textContent = age(gpsAge);
    if (id >= 0) {
      $('image-info').textContent = '影像 ' + id + '：' + rows + '/60 列（灰色為尚未收到）';
      const ctx = $('image').getContext('2d');
      const data = ctx.createImageData(80, 60);
      for (let i = 0; i < 4800; i++) {
        const v = px[i] === '1' ? 255 : px[i] === '0' ? 0 : 148;
        data.data.set([v, v, v, 255], i * 4);
      }
      ctx.putImageData(data, 0, 0);
    }
    $('status').textContent = '最後更新：' + new Date().toLocaleTimeString();
  } catch (e) {
    $('status').textContent = '讀取失敗，自動重試中';
  }
  setTimeout(update, 2000);
}
update();
</script>
</body>
</html>
)rawliteral";

int hex_value(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

//  IMG,影像編號,起始列,十六進位資料
bool handle_image(const char *text) {
  int id = 0, row = 0, start = 0;
  if (sscanf(text, "IMG,%d,%d,%n", &id, &row, &start) != 2 || start == 0) return false;
  if (row < 0 || row >= img_h || row % 8 != 0) return false;

  const char *hex = text + start;
  const int rows = (img_h - row < 8) ? img_h - row : 8;
  const int len = rows * img_w / 4;
  if ((int)strlen(hex) != len) return false;
  for (int i = 0; i < len; i++) {
    if (hex_value(hex[i]) < 0) return false;
  }

  //  編號改變或列號倒退，代表是新的一張
  if (id != image_id || row <= last_row) {
    memset(pixels, 'x', img_w * img_h);
    image_id = id;
    rows_received = 0;
  }
  last_row = row;
  rows_received += rows;

  int p = row * img_w;
  for (int i = 0; i < len; i++) {
    const int v = hex_value(hex[i]);
    for (int bit = 3; bit >= 0; bit--) pixels[p++] = (v >> bit) & 1 ? '1' : '0';
  }
  return true;
}

bool store_json(Record &record, const String &line, const char *start) {
  const int at = line.indexOf(start);
  if (at < 0 || !line.endsWith("}")) return false;
  record.json = line.substring(at);
  record.updated_ms = millis();
  return true;
}

void process_line(const String &line) {
  recent[recent_next] = line;
  recent_next = (recent_next + 1) % log_size;

  const int img = line.indexOf("IMG,");
  if (img >= 0) {
    if (!handle_image(line.c_str() + img)) Serial.println("Bad image packet.");
    return;
  }
  if (store_json(sensor_record, line, "{\"pressure\"")) return;
  if (store_json(gps_record, line, "{\"lat\"")) return;
  if (store_json(event_record, line, "{\"event\":\"accel_limit\"")) return;
  store_json(imu_record, line, "{\"roll\"");
}

long age_of(const Record &record) {
  if (record.json.length() == 0) return -1;
  return (long)((millis() - record.updated_ms) / 1000);
}

//  回應格式 (一行一項)：感測、GPS、六軸、IMU 警報、狀態、影像、最近收到的資料
void handle_data() {
  String body;
  body.reserve(8192);
  body += sensor_record.json + "\n";
  body += gps_record.json + "\n";
  body += imu_record.json + "\n";
  body += event_record.json + "\n";
  body += String(image_id) + " " + String(rows_received) + " " +
          String(age_of(sensor_record)) + " " + String(age_of(gps_record)) + " " +
          String(age_of(imu_record)) + " " + String(lora_rx_bytes) + "\n";
  body += pixels;
  body += "\n";
  for (int i = 0; i < log_size; i++) {  //  由舊到新
    body += recent[(recent_next + i) % log_size] + "\n";
  }
  server.send(200, "text/plain; charset=utf-8", body);
}

}

void web_task(void *pvParameters) {
  memset(pixels, 'x', img_w * img_h);

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", index_html);
  });
  server.on("/data", HTTP_GET, handle_data);
  server.begin();

  for (;;) {
    String *data = nullptr;
    while (xQueueReceive(lora_rx_queue, &data, 0) == pdPASS) {
      process_line(*data);
      delete data;
    }
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
