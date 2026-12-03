#include <Arduino.h>
#include <WebServer.h>
#include "Module.h"

//  這些資料只有 web_task 會讀寫，所以不需要鎖
namespace {

const int log_size = 10;

WebServer server(web_port);

struct Record {
  String json;
  uint32_t updated_ms = 0;
};
Record sensor_record, gps_record, imu_record, event_record;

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
  store_json(imu_record, line, "{\"roll\"");
}

long age_of(const Record &record) {
  if (record.json.length() == 0) return -1;
  return (long)((millis() - record.updated_ms) / 1000);
}

//  回應格式 (一行一項)：感測、GPS、六軸、IMU 警報、狀態、最近收到的資料
void handle_data() {
  String body;
  body.reserve(2048);
  body += sensor_record.json + "\n";
  body += gps_record.json + "\n";
  body += imu_record.json + "\n";
  body += event_record.json + "\n";
  body += String(age_of(sensor_record)) + " " + String(age_of(gps_record)) + " " +
          String(age_of(imu_record)) + " " + String(lora_rx_bytes) + "\n";
  for (int i = 0; i < log_size; i++) {  //  由舊到新
    body += recent[(recent_next + i) % log_size] + "\n";
  }
  server.send(200, "text/plain; charset=utf-8", body);
}

}

void web_task(void *pvParameters) {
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
