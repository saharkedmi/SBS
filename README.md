# SmartSafe Pro 🔒

<img width="211" height="192" alt="1781762620904" src="https://github.com/user-attachments/assets/e3b03a81-4edf-4e9a-88eb-798c9aa50b14" />
<img width="209" height="192" alt="1781762613920" src="https://github.com/user-attachments/assets/5638c342-b6c2-4c69-ab2c-1aa2ebd74b0e" />


**ESP32-based smart safe controller** with RFID card access, Home Assistant integration, remote web unlock, temperature/humidity monitoring, and deep-sleep power management.

---

## Table of Contents

- [Overview](#overview)
- [Features](#features)
- [Hardware](#hardware)
- [Software Stack](#software-stack)
- [Configuration](#configuration)
- [Web Interface](#web-interface)
- [REST API](#rest-api)
- [MQTT / Home Assistant Integration](#mqtt--home-assistant-integration)
- [State Machine](#state-machine)
- [Power Management](#power-management)
- [RTC Data Buffer](#rtc-data-buffer)
- [Building & Flashing](#building--flashing)
- [Security Notes](#security-notes)

---

## Overview

SmartSafe Pro turns an ESP32-S3 into an electronic safe controller. It reads **Wiegand 26-bit RFID cards**, serves a web interface over Wi-Fi, publishes sensor and access events to **Home Assistant via MQTT autodiscovery**, and saves battery with **deep sleep**: it wakes on touch, on a 10-minute timer, or when a door that was left open closes.

A worm gearmotor turns a crank half a turn and slides two bolts. A Hall sensor at each end of travel tells the firmware where the bolts really are, and the worm gear holds them with no power. A servo can be used instead: build with `-D LOCK_DRIVE=0`.

> **Firmware 3.x runs on main board v2.1 only.** Older hardware has other pins and no power switches: keep it on 2.2.4.

---

## Features

| Category | Details |
|---|---|
| **Access control** | Wiegand 26-bit RFID reader; unlimited cards stored in NVS flash |
| **Edit mode** | Present master card to toggle registration/deletion of other cards |
| **Remote unlock** | Authenticated HTTP GET with API token; 2 s cooldown protection |
| **Environmental** | DS18B20 temperature |
| **Battery** | 6-sample ADC window with median-based outlier filtering; averaged value updated every minute, reported to MQTT every 10 minutes |
| **Web dashboard** | Single-page app (Hebrew RTL), live polling every 5 s |
| **Web monitor** | Raw sensor data, machine state, last RFID code at `/monitor` |
| **Servo calibration** | Browser-based page at `/calib`: test both ends and swap the direction, saved to NVS |
| **Door sensor** | The bolts are driven out only after the door has read closed for 2 s |
| **Power status** | USB-C, solar or battery, and the charger state, on the dashboard and in the API |
| **Dual Wi-Fi** | `WiFiMulti` fallback between two configured networks |
| **MQTT** | Home Assistant MQTT autodiscovery for temperature, humidity, battery, lock state, last event, boot count |
| **Deep sleep** | Sleeps after 5 min idle; wakes on touch, a 10-minute timer, or the door closing while not locked |
| **Offline buffering** | Up to 72 sensor records survive deep sleep in RTC RAM and are flushed to MQTT on next connection |

---

## Hardware

Main board v2.1, ESP32-S3-WROOM-1 **N16R8** (GPIO 35–37 belong to the PSRAM and stay unused).

| Signal | GPIO | Notes |
|---|---|---|
| Wiegand D0 / D1 | 42 / 41 | Level shifted on the board |
| Reader 12 V enable | 14 | Load switch and boost converter |
| Touch button | 7 | Active HIGH, EXT0 wake |
| Door sensor (reed) | 9 | To GND, LOW = door closed, EXT1 wake |
| DS18B20 | 16 | OneWire |
| Lock motor IN1 / IN2 | 12 / 13 | DRV8213, connector J12, current limited to 0.4 A by R70 = 6.2K: I = 0.51 V / (R70 × 205 µA/A) |
| Lock motor current | 5 | 1.27 V per A with R70 = 6.2K |
| End sensors: locked / open | 10 / 11 | J13, LOW at that end |
| End sensor supply | 3 | On only while moving and at wake-up |
| Servo signal / power enable | 8 / 21 | Fallback on J6, power only while moving |
| LED data / power enable | 6 / 47 | 14 × WS2812: 12 in the ring, then lock light, then battery light |
| Battery ADC / divider enable | 4 / 15 | ÷2, connected only while sampling |
| Charger PG / STAT1 / STAT2 | 17 / 18 / 19 | MCP73871, open drain |
| Input selector status | 20 | TPS2116: HIGH = USB-C, LOW = solar, valid only while PG is LOW |
| 4.5 V rail power good | 48 | |

Every enable has a pull-down on the board, so it is off in deep sleep. GPIO 19/20 are the chip's USB pins; the firmware switches the USB peripheral off to use them as inputs.

---

## Software Stack

```
PlatformIO / Arduino framework on espressif32
│
├── ESPAsyncWebServer-esphome  ^3.1.0   — async HTTP server
├── OneWire, DallasTemperature           — DS18B20 driver
├── Adafruit NeoPixel                    — status LEDs
├── ESP32Servo                           — lock servo
└── PubSubClient                ^2.8     — MQTT client
```

See [platformio.ini](platformio.ini) for the full build configuration.

---

## Configuration

> **Do not commit credentials to version control.** Move the block below into a `include/secrets.h` file and add it to `.gitignore`.

```cpp
// include/secrets.h  (excluded from git)
#pragma once

// Wi-Fi — add up to two networks; WiFiMulti connects to the strongest available
const char* ssid      = "YOUR_WIFI_SSID";
const char* password  = "YOUR_WIFI_PASSWORD";

// Web dashboard (HTTP Basic Auth)
const char* www_username = "admin";
const char* www_password = "YOUR_WEB_PASSWORD";

// REST API token  (sent as ?t=<token> in /open requests)
const char* api_token = "YOUR_API_TOKEN";

// MQTT broker (Home Assistant IP)
const char* mqtt_server = "192.168.x.x";
const char* mqtt_user   = "YOUR_MQTT_USER";
const char* mqtt_pass   = "YOUR_MQTT_PASSWORD";

// Master RFID card code (uint32) — toggles edit mode
uint32_t masterKey = YOUR_MASTER_CARD_CODE;
```

### Timing constants

At the top of `src/main_s3.cpp`; the door and lock timings are in `include/lock_logic.h`.

| Macro | Default | Purpose |
|---|---|---|
| `DOOR_SETTLE_MS` | 2 000 ms | Door must read closed this long before the bolts move out |
| `LOCK_HOLD_MS` | 10 000 ms | Time to pull the door open after an unlock |
| `MOTOR_OVERRUN_MS` | 400 ms | Keeps running after the end sensor switches; tune so the crank stops at dead centre (`include/lock_motor.h`) |
| `MOTOR_TIMEOUT_MS` | 5 000 ms | Per attempt |
| `MOTOR_ATTEMPTS` | 3 | Attempts per move, each in the opposite direction |
| `LOCK_RETRY_MS`, `LOCK_MAX_FAILS` | 60 s, 3 | Wait after a failed lock, and when to give up |
| `SERVO_DETACH_MS` | 1 500 ms | Servo is powered this long per move |
| `SLEEP_TIMEOUT_MS` | 300 000 ms | Idle time before deep sleep |
| `DOOR_WAKE_TIMEOUT_MS` | 60 000 ms | Same, after waking only to lock the door |
| `REPORT_INTERVAL_US` | 600 s | Deep-sleep report interval |

If the servo turns the wrong way, swap the direction in `/calib`.

---

## Web Interface

### Dashboard (`/`)

Served at `http://smartsafe.local` (mDNS) or the device IP on port 80. Protected by HTTP Basic Auth.

- Lock state icon (animates on unlock)
- Temperature, humidity, battery percentage with bar
- Wi-Fi RSSI signal strength
- System uptime
- Card management (list, delete)
- Activity log (last 15 events)
- Remote unlock button

### Monitor (`/monitor`)

Raw diagnostic view — no authentication required on the local network:
- DS18B20 reading
- Battery ADC raw value, voltage, and filtered average
- Current machine state
- Last RFID code scanned

### Calibration (`/calib`)

Browser-based servo tuning page (HTTP Basic Auth):
- Test both end positions. This moves the bolts even with the door open
- Save the direction permanently to NVS
- Changes take effect immediately without reboot

---

## REST API

All endpoints require HTTP Basic Auth unless noted.

| Method | Endpoint | Description | Response |
|---|---|---|---|
| `GET` | `/` | Serve HTML dashboard | `200 text/html` |
| `GET` | `/open?t=<token>` | Unlock the safe | `200 OK`, `403 Invalid Token`, `429 Cooldown` |
| `GET` | `/api/status` | JSON system state | see below |
| `GET` | `/api/cards` | List authorised cards | `{"cards":["12345","67890"]}` |
| `POST` | `/api/cards/delete?id=<code>` | Remove a card | `200 OK`, `404 Not found` |
| `GET` | `/api/log` | Activity log (newest first) | `{"log":[{"time":"00:01:23","msg":"..."}]}` |
| `GET` | `/monitor` | Raw sensor monitor page | `200 text/html` |
| `GET` | `/api/monitor` | Raw sensor data JSON | `200 application/json` |
| `GET` | `/calib` | Servo calibration page | `200 text/html` |
| `POST` | `/api/calib` | Save calibration settings | `200 OK` |

### `/api/status` response

```json
{
  "state":    "IDLE",
  "temp":     24.5,
  "hum":      55,
  "battery":  78,
  "rssi":     -62,
  "uptime":   143,
  "buffered": 0,
  "locked":      true,
  "door_closed": true,
  "source":      "solar",
  "charge":      "charging"
}
```

`state` is one of `IDLE`, `READER_ACTIVE`, `LOCK_OPEN`. `source` is `usb`, `solar` or `battery`. `charge` is `charging`, `full`, `fault` (cell temperature or timer) or `off`. The example is not complete.

---

## MQTT / Home Assistant Integration

The device publishes MQTT autodiscovery messages on first connect, so entities appear in Home Assistant automatically under the **SmartSafe Pro** device.

### Topics

| Topic | Payload | Retained |
|---|---|---|
| `homeassistant/sensor/smartsafe_pro/temperature/config` | HA discovery JSON | ✓ |
| `homeassistant/sensor/smartsafe_pro/humidity/config` | HA discovery JSON | ✓ |
| `homeassistant/sensor/smartsafe_pro/battery/config` | HA discovery JSON | ✓ |
| `homeassistant/binary_sensor/smartsafe_pro/lock/config` | HA discovery JSON | ✓ |
| `homeassistant/binary_sensor/smartsafe_pro/door/config` | HA discovery JSON | ✓ |
| `homeassistant/sensor/smartsafe_pro/last_event/config` | HA discovery JSON | ✓ |
| `homeassistant/sensor/smartsafe_pro/boot_count/config` | HA discovery JSON | ✓ |
| `smartsafe/state` | `{"temp":24.5,"hum":55,"battery":78,"locked":true,"door_closed":true,"boot_count":12}` | ✓ |
| `smartsafe/events` | `{"event":"rfid_open","card":123456,"uptime":143}` | ✗ |
| `smartsafe/availability` | (reserved) | — |

### Event types

| `event` value | Trigger |
|---|---|
| `rfid_open` | Authorised RFID card presented |
| `web_open` | Remote unlock via web dashboard |
| `denied` | Unknown RFID card presented |
| `door_left_open` | Going to sleep with the door open |
| `lock_failed`, `unlock_failed` | The motor jammed, an end sensor failed or the end was not reached |
| `not_locked` | Going to sleep with the door closed but not locked, after locking failed |

The lock entity follows the Home Assistant convention for `device_class: lock`: **on = unlocked**. Before 3.0.0 it was the other way round.

---

## State Machine

- **IDLE** — reader off. Deep sleep after 5 minutes.
- **READER_ACTIVE** — reader powered, waiting for a card; times out to IDLE.
- **LOCK_OPEN** — unlocked by a card or from the web; ends when the bolts lock again.

Locking does not depend on the state. The bolts move out when all of these hold:

1. They are not already known to be locked.
2. The door has read closed for 2 seconds without a break.
3. The door was opened since the unlock, or 10 seconds have passed.

If the door is pulled open while the bolts are coming out, they go back in. With the door open nothing locks, for as long as it takes. After a power loss the firmware reads the end sensors and locks once the door reads closed. It never unlocks a locked safe by itself.

If the motor jams it stops, then tries again in the other direction, three attempts in all. After three failed locks it gives up until the door moves or someone uses the safe, and reports `lock_failed`. If the door sensor fails or is unplugged the safe does not lock, and reports so.

**Edit mode** (card management) is entered by presenting the master card while in `READER_ACTIVE`. The next card scanned is registered if unknown, or deleted if it already exists.

---

## Power Management

| Wake reason | Behaviour |
|---|---|
| **Boot** | Full init, reader on; locks if the door is closed |
| **Touch** | Full init, reader on |
| **Timer (10 min)** | Reads temperature and battery, publishes over MQTT, returns to sleep |
| **Door closed** | Only armed when sleeping unlocked: locks, stays awake 1 minute, sleeps |

---

## RTC Data Buffer

Up to **72 records** survive across deep-sleep cycles in RTC RAM (`RTC_DATA_ATTR`). Each record is 20 bytes:

```cpp
struct SensorRecord {
    uint32_t timestamp_s;  // millis()/1000 at recording time
    float    temp;
    float    hum;
    uint8_t  battery_pct;
    uint8_t  lock_state;   // 0=IDLE, 2=LOCK_OPEN
    uint8_t  event_type;   // 0=periodic, 1=rfid_open, 2=web_open, 3=denied
    uint8_t  reserved;
    uint32_t card_code;
};
// Total: 20 bytes × 72 entries = 1 440 bytes of RTC RAM
```

On the next successful MQTT connection all buffered records are flushed with a `"buffered":true` flag so Home Assistant history remains continuous.

---

## Building & Flashing

**Requirements:** PlatformIO Core ≥ 6.x or the PlatformIO IDE extension for VS Code.

```bash
# Install dependencies and build
pio run

# Flash (adjust upload_port in platformio.ini)
pio run --target upload

# Lock logic unit tests on the PC
pio test -e native

# Open serial monitor at 115 200 baud
pio device monitor
```

---

## Security Notes

1. **Credentials in source** — The repository template ships with placeholder strings. Always move real secrets to `include/secrets.h` and add that file to `.gitignore` before pushing.

2. **HTTP only** — The web dashboard uses plain HTTP. On an untrusted network, consider placing the device behind a reverse proxy with TLS, or restricting access to a trusted VLAN.

3. **HTTP Basic Auth** — Credentials are sent Base64-encoded (not encrypted) on every request. Use a strong, unique password.

4. **API token** — The `/open` endpoint validates a static bearer token. Rotate it regularly and never reuse it elsewhere.

5. **MQTT** — The broker should require authentication (already configured). Consider enabling TLS on the broker and switching `PubSubClient` to `WiFiClientSecure`.

6. **Master card code** — Treat the master card UID as a secret. Anyone who knows it (or physically has the card) can add or remove access cards.
