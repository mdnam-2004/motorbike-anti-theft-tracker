# Hardware test plan

Tests that need the real device. Fill the tables with measured values; leave a cell
empty rather than estimating. Software-only checks (build, host unit tests, QEMU boot,
dashboard with `tools/sim_device.py`) are listed at the end.

## T1. Vibration detection and false alarms
Armed, entry delay 5 s, threshold 150 mg × 3 samples. For each action, repeat n = 20.

| Action | Expected | Alarms / n |
|---|---|---|
| Single knock on the seat | no alarm (single impact) | |
| Push the bike 2 m | ALARM | |
| Sit on the bike | ALARM | |
| Truck passing nearby / wind | no alarm | |
| Rain on the cover (if possible) | no alarm | |

Detection rate = alarms / n; report the 95 % Clopper–Pearson interval.

## T2. Alarm latency (trigger → siren, SMS, call, dashboard)
Start a stopwatch/phone video at the trigger. n = 10.

| # | Trigger | Siren (s) | MQTT on dashboard (s) | SMS received (s) | Call rings (s) |
|---|---|---|---|---|---|

## T3. GPS
- Cold start TTFF outdoors (n = 5) and warm start (n = 5).
- Static accuracy: 10 min at a known point, 1 fix/s → mean distance, 95th percentile.
- Geofence: walk the bike away, record the distance when ALARM (cause MOVED) fires.

## T4. 4G coverage loss and store-and-forward
Put the device in a metal box (Faraday cage), trigger an alarm, wait 2 min, take it out.

| # | Time in box | SMS retry delivered? | Events on dashboard after reconnect | Order correct? | Duplicates? |
|---|---|---|---|---|---|

## T5. Power
- Current at 12 V input: DISARMED awake, ARMED awake, ALARM (siren on), LTE TX peak.
- With `POWER_SAVE_ENABLE 1`: sleep current, wake-on-vibration latency.
- Unplug 12 V: does the 18650 keep the device running? For how long?

## T6. RFID / ignition / relay
- Card ARM/DISARM success rate at 0–3 cm (n = 20), unknown card rejected.
- Ignition ON while armed → ALARM (n = 10).
- Relay cut: engine cannot start while latched; starts normally after DISARM.

## Software checks (no hardware)
| Check | Command |
|---|---|
| Firmware build, ESP-IDF v6.1 | `cd firmware && idf.py build` |
| Host unit tests (FSM, event queue) | `make -C firmware/test/host` |
| QEMU boot (peripherals absent) | `idf.py qemu` (set `OTA_BUTTON_GPIO -1`: QEMU reads GPIO0 low) |
| Dashboard with simulated device | local broker + `python tools/sim_device.py` |
