# ESP32 Sensor Hub

Firmware for the Telemetry System V2 Sensor Hub. It runs on an ESP32-WROOM-32 DevKit and is built with **ESP-IDF** and **FreeRTOS**. You build and flash it with **PlatformIO** in VS Code.

The hub reads motion from an MPU6050 IMU and position from a NEO-6M GPS. It logs both to a microSD card and streams them live over Wi-Fi to the Raspberry Pi 5 via MQTT.

## Features

- **IMU:** 3-axis acceleration (g) and angular rate (deg/s)
- **GPS:** latitude, longitude, speed, altitude, satellites, and UTC date/time
- **SD logging:** a new `datalog-N.txt` file each boot, flushed every second
- **Live telemetry:** JSON over MQTT to the on-board broker
- **Status LED:** shows whether Wi-Fi and MQTT are connected
- **Self-recovery:** reconnects Wi-Fi, MQTT, the SD card and the IMU on its own

## Getting started

1. Install VS Code and the **PlatformIO IDE** extension.
2. Open this folder in VS Code.
3. In the PlatformIO sidebar under **esp32dev**, click **Upload and Monitor**.

The first build downloads the ESP32 toolchain, which takes a few minutes.

Pin connections are listed in `Pin_Assignment.xlsx`.

## Configuration

To change pins, Wi-Fi, the MQTT broker, topics or the sample rate, go to the PlatformIO sidebar under **esp32dev** and choose **Platform → Run Menuconfig → Sensor Hub Configuration**.

| Setting | Default |
|---|---|
| Sample rate | 2 Hz (500 ms) |
| Wi-Fi | `c1telem-onboard` |
| MQTT broker | `mqtt://10.42.0.5:1883` |
| Publish topic | `esp32/sensor1` |

## Output

SD card and serial monitor:
```
Index:1, AccelX:0.113g, AccelY:0.267g, AccelZ:0.986g, GyroX:-1.588dps, GyroY:0.076dps, GyroZ:0.038dps, Lat:13.820363, Lon:121.277481, Speed:0.04, Alt:106.66, Date:2025-11-26, Time:07:25:54
```

MQTT (`esp32/sensor1`):
```json
{"idx":1,"ax":0.113,"ay":0.267,"az":0.986,"gx":-1.588,"gy":0.076,"gz":0.038,"lat":13.820363,"lon":121.277481,"speed_kmh":0.04,"alt":106.66,"sats":8,"time":"2025-11-26T07:25:54"}
```

## Project layout

```
platformio.ini        board and build settings
sdkconfig.defaults    ESP-IDF defaults
Pin_Assignment.xlsx   ESP32 pin map
src/                  firmware source
test/host/            PC unit tests
```
