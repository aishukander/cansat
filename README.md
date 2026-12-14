# CanSat Satellite

ESP32-S3 satellite firmware for collecting sensor readings, sending telemetry over LoRa, serving a live web dashboard, and capturing images to an SD card.

## Requirements and setup

- DFRobot FireBeetle 2 ESP32-S3 (configured in `platformio.ini`)
- PlatformIO Core with the Espressif 32 platform
- Wi-Fi credentials in `include/secrets.h`

Create the ignored credentials header from the template, then edit it:

```sh
cp include/secrets.example.h include/secrets.h
```

### Build and run

Upload the satellite firmware:

```sh
cd cansat_satellite
~/.platformio/penv/bin/platformiorun -t upload
~/.platformio/penv/bin/platformio device monitor
```

In another terminal, upload the client firmware:

```sh
cd cansat_client
~/.platformio/penv/bin/platformio run -t upload
~/.platformio/penv/bin/platformio device monitor
```

The device prints its Wi-Fi IP address during startup. Open `http://<device-ip>/` to use the dashboard. Do not commit `include/secrets.h`.

## Task and data flow

```mermaid
flowchart LR
  setup["setup()<br/>initialize hardware, queues and tasks"]

  subgraph Producers["Sensor and event producers"]
    bme["BME280 over SPI"] --> sensorTask["sensor_task<br/>about 1 s"]
    sensorTask -->|overwrite latest| sensorQueue[("sensor_queue")]
    light["Light sensor on ADC"] --> lightTask["light_task<br/>about 1 s"]
    lightTask -->|overwrite latest| lightQueue[("light_queue")]
    gps["GPS over UART2"] --> gpsTask["gps_task<br/>parse NMEA"]
    gpsTask --> gpsState[["GPS snapshot"]]
    mpu["MPU6050 over Wire1"] --> imuTask["imu_task<br/>about 20 ms"]
    imuTask --> imuState[["IMU snapshot"]]
    imuTask -->|acceleration event| captureQueue[("imu_capture_queue")]
    captureQueue --> captureTask["imu_capture_task"]
    captureTask --> camera["Camera"]
    captureTask --> sd["SD card"]
    captureTask -->|event report| txQueue
  end

  setup --> sensorTask
  setup --> lightTask
  setup --> gpsTask
  setup --> imuTask
  setup --> captureTask

  subgraph Network["Network and telemetry"]
    sensorQueue --> returnTask["lora_return_task<br/>collect telemetry about every 2 s"]
    lightQueue --> returnTask
    gpsState --> returnTask
    imuState --> returnTask
    returnTask --> txQueue[("lora_tx_queue")]
    txQueue --> txTask["lora_tx_task"]
    txTask --> uart1["UART1"]
    uart1 --> radio["LoRa module"]
    radio --> ground["LoRa ground station"]
    ground -->|CMD,CAPTURE,id| radio
    radio --> rxTask["lora_rx_task"]
    rxTask --> rxQueue[("lora_rx_queue")]
    rxQueue --> commandTask["lora_command_task"]
    commandTask -->|remote capture request| captureQueue
    captureTask -->|capture result| txQueue

    sensorQueue --> webTask["web_task"]
    lightQueue --> webTask
    gpsState --> webTask
    imuState --> webTask
    webTask -->|HTTP :80| browser["Web browser"]
    webTask -->|SSE push :81| browser
    browser -->|preview / capture requests| webTask
  end

  setup --> returnTask
  setup --> txTask
  setup --> webTask
```

- `sensor_queue` and `light_queue` each hold the latest reading; their producer tasks overwrite the previous value.
- The dashboard receives independent `sensor`, `gps`, `imu`, and `event` server-sent events. It updates each section when that event changes; readings are not periodically polled by the browser.
- The camera preview still requests a JPEG every 10 seconds. Manual capture returns a JPEG and saves it to SD when available.
- `imu_task` starts only when MPU6050 initialization succeeds. The image-capture worker also accepts remote capture requests, even if the IMU is unavailable.
- The client webpage's remote-capture button sends `CMD,CAPTURE,id` over LoRa and retries every three seconds until it receives the final capture result. The satellite acknowledges accepted requests, deduplicates retries, and replays cached results so a lost response does not trigger another capture. The client can issue another request after it receives the save result.

## Satellite hardware connections

```mermaid
flowchart TB
  esp["FireBeetle 2 ESP32-S3"]
  bme["BME280"]
  sd["MicroSD card"]
  mpu["MPU6050"]
  light["Light sensor"]
  gps["GPS module"]
  lora["LoRa module"]
  camera["Camera module"]
  browser["Dashboard browser"]
  ground["LoRa ground station"]

  esp <-->|"SPI, CS D7"| bme
  esp <-->|"shared SPI, CS D6"| sd
  esp <-->|"Wire1: SDA / SCL"| mpu
  light -->|"analog input A4"| esp
  gps -->|"GPS TX to D3 / Serial2 RX"| esp
  esp -->|"D14 / Serial2 TX to GPS RX"| gps
  esp <-->|"Serial1 RX/TX; M0 D10, M1 D11"| lora
  lora <-->|"LoRa radio"| ground
  esp <-->|"camera data and control GPIO"| camera
  esp <-->|"Wi-Fi"| browser
```

| Device or signal | ESP32-S3 connection |
| --- | --- |
| BME280 | SPI bus; chip select `D7` |
| MicroSD | Shares SPI bus with BME280; chip select `D6` |
| Light sensor | Analog input `A4` |
| GPS | `Serial2`, 9600 baud; GPS TX to ESP32 `D3` (RX), GPS RX to ESP32 `D14` (TX) |
| MPU6050 | `Wire1` I2C, address `0x68` or `0x69`; SDA/SCL use the board's `SDA`/`SCL` pins |
| LoRa module | `Serial1` at 9600 baud; module TX/RX connect to board `RX`/`TX`; mode pins `M0=D10`, `M1=D11`; AUX is not connected |
| Camera | GPIO pin map below; SCCB uses GPIO 1/2 and shares `Wire1` when the IMU bus is initialized |

The LoRa module is configured with address high byte `0x00`, group `0x01`, and channel `0x01` in `include/Module.h`.

Camera GPIO assignment:

| Camera signal | ESP32-S3 GPIO |
| --- | ---: |
| D0–D7 | 39, 40, 41, 4, 7, 8, 46, 48 |
| XCLK | 45 |
| PCLK | 5 |
| VSYNC | 6 |
| HREF | 42 |
| SCCB SDA / SCL | 1 / 2 |
| PWDN / RESET | Not connected (`-1`) |

### Client hardware connections

```mermaid
flowchart TB
  client["FireBeetle 2 ESP32-S3<br/>CanSat client"]
  radio["LoRa module"]
  browser["Dashboard browser"]

  client <-->|"Serial1, 9600 baud<br/>module TXD to board RX<br/>board TX to module RXD"| radio
  client -->|"D10 to M0<br/>D11 to M1"| radio
  client <-->|"Wi-Fi / HTTP"| browser
```

| Device or signal | Client connection |
| --- | --- |
| LoRa UART | `Serial1` at 9600 baud; module `TXD` to board `RX`, module `RXD` to board `TX` |
| LoRa mode pins | `M0=D10`, `M1=D11`; both are set HIGH during configuration and LOW for normal transmission |
| LoRa AUX | Not connected |
| Ground | Connect client and LoRa module grounds together |

The LoRa module is configured with address high byte `0x00`, group `0x01`, and channel `0x01` in `include/Module.h`.

## Web endpoints

| Endpoint | Purpose |
| --- | --- |
| `/` | Dashboard |
| `/data/sensor` | Sensor and light readings as JSON |
| `/data/gps` | GPS readings as JSON |
| `/data/imu` | IMU readings as JSON |
| `/data/event` | Latest IMU event as JSON |
| `/data` | Combined JSON compatibility endpoint |
| `http://<device-ip>:81/events` | Server-sent events: `sensor`, `gps`, `imu`, and `event` |
| `/preview` | Capture and return a JPEG preview |
| `/capture` | Capture, save to SD, and return a JPEG; the saved path is in `X-SD-File` |

The SD card is optional at startup. If it is unavailable, live readings and camera preview remain available, but saving captures to SD will fail.
