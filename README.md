# Motorbike Anti-Theft Tracker

ESP32-based anti-theft and GPS tracking unit for motorbikes. It detects tampering
(vibration, ignition, geofence breach, tip-over), cuts the ignition, sounds a siren,
alerts the owner by SMS, voice call and MQTT over LTE Cat-1, and spends most of its
parked life in deep sleep to protect the vehicle battery.

![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v6.1-red) ![MCU](https://img.shields.io/badge/MCU-ESP32-blue) ![License](https://img.shields.io/badge/license-MIT-green)

## Features

- **Arm / disarm** with an RFID card (RC522), SMS command or the web dashboard (PIN-protected).
- **Intrusion detection**
  - LIS3DSH accelerometer with software motion detection while awake and an on-chip
    state machine that wakes the ESP32 from deep sleep.
  - Debounced ignition sense via PC817 opto-coupler.
  - GPS geofence (catches low-vibration theft such as lifting onto a truck).
  - Tip-over detection from the gravity vector captured at arming.
- **Entry delay** filters single impacts and lets the owner wake the unit and present the card.
- **Response**: ignition cut relay (fail-safe NC contact), 12 V siren, SMS with Google Maps link,
  voice call, MQTT status every 10 s while in alarm.
- **Store-and-forward**: arm, disarm, alarm and tip-over events are queued in flash (NVS, 32 records)
  while there is no LTE coverage and published oldest-first when the connection returns; a failed
  alarm SMS is retried every 60 s.
- **Remote control**: retained MQTT commands with sequence numbers, so a sleeping device
  executes each command exactly once when it wakes.
- **Low power**: ESP32 deep sleep, modem DTR sleep (network kept), GPS backup mode,
  RC522 hard power-down, timer heartbeats, adaptive wake thresholds and noisy-pin lockout.
- **WiFi OTA** with rollback: SoftAP upload page at `192.168.4.1`, triggered from the
  dashboard or the BOOT button.
- **Diagnostics**: reset reason, brown-out counter, modem reboot counter, signal quality and
  battery voltage are published to the dashboard.

## System architecture

```mermaid
flowchart LR
    subgraph Sensors
        ACC[LIS3DSH<br/>I2C + INT1]
        IGN[Ignition<br/>PC817]
        RFID[RC522<br/>SPI]
        GPS[BZ-251 GPS<br/>UART]
    end
    subgraph ESP32
        FSM[alarm_task<br/>FSM + entry delay]
        NT[notify_task<br/>modem I/O]
        PM[power_mgr<br/>deep sleep]
        OTA[ota_mgr<br/>SoftAP OTA]
    end
    subgraph Actuators
        RL[Ignition cut relay]
        SR[Siren relay]
        LED[Status LED]
    end
    MODEM[A7682S LTE<br/>SMS / call / MQTT]
    WEB[Web dashboard<br/>MQTT over WSS]

    ACC & IGN & RFID --> FSM
    GPS --> NT
    FSM --> RL & SR & LED
    FSM --> NT --> MODEM <--> BROKER[(MQTT broker)] <--> WEB
    PM --- FSM
```

### State machine

```mermaid
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> ARMED: card / SMS / web / auto-arm
    ARMED --> DISARMED: card / SMS / web
    ARMED --> ALARM: confirmed motion / ignition / geofence
    ALARM --> ARMED: siren timeout (ignition cut kept)
    ALARM --> DISARMED: card / SMS / web
```

`ALARM` is persisted to NVS as `ARMED` plus an ignition-cut latch, so protection survives a
power loss or reset.

## Hardware

| Function | Part | Interface | ESP32 pins |
|---|---|---|---|
| MCU | ESP32-WROOM-32 DevKit | | |
| LTE modem | SIMCom A7682S | UART1 | TX 17, RX 16, DTR (optional) |
| GPS | BZ-251 (u-blox M10) | UART2 | TX 26, RX 25 |
| Accelerometer | LIS3DSH | I2C0 + INT1 | SDA 21, SCL 22, INT1 34 |
| RFID | MFRC522 | SPI3 | MISO 19, MOSI 23, SCK 18, CS 5, RST 27 |
| Ignition sense | PC817 opto-coupler | GPIO | 4 |
| Relays | 4-channel, active-low | GPIO | cut 33, siren 32 |
| Status LED | | GPIO | 15 |

All pins and thresholds are defined in [`firmware/main/app_config.h`](firmware/main/app_config.h).

## Repository layout

```
motorbike-anti-theft-tracker/
├── firmware/                 ESP-IDF project
│   ├── main/                 application: FSM, alarm/notify tasks, power, OTA
│   ├── components/           hardware drivers
│   │   ├── actuator/         relays and status LED
│   │   ├── gps_bz251/        NMEA parser, UBX power control, baud auto-detect
│   │   ├── ignition/         debounced ignition input
│   │   ├── lis3dsh/          accelerometer, motion detection, wake-up state machine
│   │   ├── modem_a7682s/     AT command layer: SMS, voice, MQTT, DTR sleep
│   │   └── rc522/            RFID reader
│   ├── test/host/            host unit tests (FSM, event queue), no ESP32 needed
│   ├── partitions.csv        dual OTA partition table (4 MB flash)
│   └── sdkconfig.defaults
├── dashboard/index.html      single-file web dashboard (Leaflet + MQTT.js)
├── tools/sim_device.py       MQTT device simulator for testing the dashboard
└── docs/                     wiring, hardware test plan
```

## Build and flash

Requires [ESP-IDF v6.1](https://docs.espressif.com/projects/esp-idf/).

```bash
cd firmware
cp main/app_secrets.h.example main/app_secrets.h   # set phone number, card UIDs, PIN, device ID
idf.py set-target esp32
idf.py build
idf.py -p <PORT> erase-flash flash monitor        # erase once: custom partition table
```

Later updates can be flashed over WiFi (see OTA below).

## Testing without hardware

```bash
make -C firmware/test/host                      # FSM transition table, event ring buffer
mosquitto -c ws.conf                            # local broker with a websockets listener
python tools/sim_device.py --broker localhost   # simulated device: arm, alarm, coverage loss
```

Open the dashboard, set the broker to `ws://localhost:9001` (or your websockets port), device
`tracker-demo`, PIN `1234`. The simulator publishes simulated data only. Hardware tests are in
[docs/test-plan.md](docs/test-plan.md); wiring is in [docs/wiring.md](docs/wiring.md).

## Configuration

| Setting | File | Notes |
|---|---|---|
| Phone numbers, RFID UIDs, OTA password, MQTT device ID, command PIN | `main/app_secrets.h` | git-ignored |
| Pins, thresholds, timings, feature switches | `main/app_config.h` | |
| `POWER_SAVE_ENABLE` | `main/app_config.h` | `0` = demo mode (always awake), `1` = deep sleep |

## Remote interfaces

**MQTT topics** (`tracker/<device_id>/...`)

| Topic | Direction | Payload |
|---|---|---|
| `status` | device → web, retained | `{"state","cause","ign","fix","lat","lon","spd","sats","csq","pwr","nw","fw",...}` |
| `event` | device → web, QoS 1 | `{"id","ts","type":"ARM\|DISARM\|ALARM\|FALL","cause","pos","lat","lon"}`, queued while offline |
| `cmd` | web → device, retained | `{"seq":<ms>,"cmd":"ARM\|DISARM\|LOCATE\|FIND\|SLEEP\|OTA","pin":"<pin>"}` |

**SMS commands** (authorized numbers only): `LOCATE`, `ARM <pin>`, `DISARM <pin>`, `FIND`.
Calling the device returns an SMS with state and location.

## Web dashboard

Open `dashboard/index.html` in a browser, set the broker URL, device ID and PIN under
**Settings**. It shows live state, a map with the track history, signal and power
diagnostics, and sends commands that are queued for sleeping devices.

## OTA update

1. Trigger OTA from the dashboard or hold **BOOT** for 3 s.
2. Join WiFi `TRACKER-OTA` with the password from `app_secrets.h`.
3. Open `http://192.168.4.1` and upload `firmware/build/motorbike_anti_theft_tracker.bin`.
4. The new image must run for 15 s before it is marked valid; otherwise the bootloader rolls back.

## Power budget notes

Sleep current is dominated by board-level parts the firmware cannot switch off
(DevKit LDO and USB-UART bridge, module power LEDs, buck converter quiescent current).
For a production build use a bare ESP32 module with a low-Iq LDO and remove indicator LEDs.

Daily consumption: `Q_day = I_sleep * t_sleep + I_awake * t_awake`.
Battery autonomy: `days ≈ 0.5 * Q_battery / Q_day` (50 % reserve keeps the engine startable).

## License

MIT, see [LICENSE](LICENSE).
