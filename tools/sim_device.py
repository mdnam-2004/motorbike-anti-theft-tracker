#!/usr/bin/env python3
"""
Device simulator for the web dashboard (no hardware needed).

Publishes the same MQTT messages as firmware v1.4.0:
  tracker/<id>/status  retained status JSON (state, cause, fix, lat, lon, csq, ...)
  tracker/<id>/event   queued security events (store-and-forward, QoS 1)
and executes commands from tracker/<id>/cmd ({"seq","cmd","pin"}) like the firmware.

Everything it sends is SIMULATED data: use it to test or demo the dashboard,
never as a measurement of the real device.

  pip install paho-mqtt
  python tools/sim_device.py --broker localhost --device tracker-demo --pin 1234 --scenario demo

Scenario "demo": DISARMED -> ARM -> vibration -> ALARM, vehicle moves (track on the map),
4G coverage lost for 20 s (tip-over event queued), coverage back -> queued events flushed.
"""

import argparse
import json
import math
import threading
import time

import paho.mqtt.client as mqtt

FW = "1.4.0-sim"


def haversine_m(lat1, lon1, lat2, lon2):
    """Same great-circle distance as distance_m() in alarm_task.c"""
    r, d2r = 6371000.0, math.pi / 180
    dlat, dlon = (lat2 - lat1) * d2r, (lon2 - lon1) * d2r
    a = math.sin(dlat / 2) ** 2 + math.cos(lat1 * d2r) * math.cos(lat2 * d2r) * math.sin(dlon / 2) ** 2
    return 2 * r * math.atan2(math.sqrt(a), math.sqrt(1 - a))


class SimDevice:
    def __init__(self, args):
        self.a = args
        self.state = "DISARMED"
        self.cause = ""
        self.lat, self.lon = args.lat, args.lon
        self.spd = 0.0
        self.fix = True
        self.online = True          # Simulated 4G coverage
        self.latched = False
        self.fall = False
        self.park = None            # Parking spot captured at arming (geofence)
        self.ack, self.res = 0, ""
        self.last_seq = 0
        self.queue = []             # Store-and-forward events, same JSON as evt_to_json()
        self.next_id = 1
        self.t0 = time.time()
        self.lock = threading.Lock()
        base = f"tracker/{args.device}/"
        self.t_status, self.t_cmd, self.t_event = base + "status", base + "cmd", base + "event"
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"{args.device}-sim")
        self.c.on_connect = self.on_connect
        self.c.on_message = self.on_message

    # ---------------------------------------------------------------- MQTT
    def on_connect(self, c, u, flags, rc, props=None):
        c.subscribe(self.t_cmd, qos=1)
        self.publish_status()

    def on_message(self, c, u, msg):
        try:
            m = json.loads(msg.payload.decode())
        except ValueError:
            return
        seq, cmd, pin = int(m.get("seq", 0)), m.get("cmd", ""), m.get("pin", "")
        if not seq or seq <= self.last_seq:
            return                                   # Stale retained command
        self.last_seq = seq
        if cmd != "LOCATE" and pin != self.a.pin:
            res = "pin"
        elif cmd == "ARM":
            self.set_state("ARMED"); res = "ok"
        elif cmd == "DISARM":
            self.set_state("DISARMED"); res = "ok"
        elif cmd in ("LOCATE", "FIND"):
            res = "ok"
        elif cmd == "SLEEP":
            res = "busy" if self.state == "ALARM" else "ok"
        else:
            res = "bad"
        self.ack, self.res = seq, res
        print(f"[cmd] {cmd} -> {res}")
        self.publish_status()

    def publish_status(self):
        if not self.online:
            return
        m = {
            "state": self.state, "cause": self.cause if self.state == "ALARM" else "",
            "ign": False, "lt": self.latched, "csq": 21, "up": int(time.time() - self.t0),
            "per": 10 if self.state == "ALARM" or self.latched else 300,
            "ts": int(time.time()), "pwr": "awake", "nw": 0, "wk": "POWERON", "fw": FW,
            "ota": False, "aa": False, "rr": "POWERON", "rc": 0, "fall": self.fall,
            "evq": len(self.queue),
        }
        if self.ack:
            m.update(ack=self.ack, res=self.res)
        if self.park and self.state != "DISARMED":
            m.update(pk=[round(self.park[0], 6), round(self.park[1], 6)],
                     dist=int(haversine_m(self.park[0], self.park[1], self.lat, self.lon)))
        if self.fix:
            m.update(fix=True, lat=round(self.lat, 6), lon=round(self.lon, 6),
                     spd=round(self.spd, 1), sats=9)
        else:
            m["fix"] = False
        self.c.publish(self.t_status, json.dumps(m, separators=(",", ":")), qos=1, retain=True)

    # ---------------------------------------------------------- Events
    def add_event(self, typ, cause=""):
        e = {"id": self.next_id, "ts": int(time.time()), "type": typ, "cause": cause,
             "pos": 1 if self.fix else 0}
        if self.fix:
            e.update(lat=round(self.lat, 6), lon=round(self.lon, 6))
        self.next_id += 1
        self.queue.append(e)
        print(f"[evq] queued {typ} {cause} ({len(self.queue)} pending)")

    def flush(self):
        """Runs in its own thread: waiting for PUBACK inside a paho callback would deadlock."""
        while self.online and self.queue:
            e = self.queue[0]
            info = self.c.publish(self.t_event, json.dumps(e, separators=(",", ":")), qos=1)
            info.wait_for_publish(timeout=5)
            if not info.is_published():
                break
            self.queue.pop(0)
            print(f"[evq] delivered #{e['id']} {e['type']}")

    def set_state(self, st, cause=""):
        if st == self.state:
            return
        prev, self.state = self.state, st
        if st == "ALARM":
            self.cause, self.latched = cause, True
            self.add_event("ALARM", cause)
        elif st == "DISARMED":
            self.latched, self.fall, self.spd, self.park = False, False, 0.0, None
            self.add_event("DISARM")
        elif st == "ARMED" and prev != "ALARM":
            self.park = (self.lat, self.lon)
            self.add_event("ARM")
        print(f"[fsm] {prev} -> {st}")
        self.publish_status()

    # ---------------------------------------------------------- Scenario
    def move(self, metres, bearing_deg):
        d = metres / 6371000.0
        b = math.radians(bearing_deg)
        la1, lo1 = math.radians(self.lat), math.radians(self.lon)
        la2 = math.asin(math.sin(la1) * math.cos(d) + math.cos(la1) * math.sin(d) * math.cos(b))
        lo2 = lo1 + math.atan2(math.sin(b) * math.sin(d) * math.cos(la1),
                               math.cos(d) - math.sin(la1) * math.sin(la2))
        self.lat, self.lon = math.degrees(la2), math.degrees(lo2)

    def scenario_demo(self):
        step = self.a.step
        time.sleep(step)
        print("[sim] owner presents card: ARM"); self.set_state("ARMED"); time.sleep(2 * step)
        print("[sim] vibration confirmed after entry delay: ALARM"); self.set_state("ALARM", "MOTION")
        for i in range(8):                     # Vehicle pushed away ~15 km/h
            time.sleep(step); self.spd = 15.0; self.move(40, 60 + 5 * i); self.publish_status()
        print("[sim] 4G coverage lost"); self.online = False
        time.sleep(step); self.move(40, 100)
        self.fall = True; self.add_event("FALL")          # Queued: no coverage
        time.sleep(self.a.offline)
        print("[sim] 4G coverage back"); self.online = True
        time.sleep(1); self.publish_status()
        time.sleep(2 * step); self.spd = 0.0; self.publish_status()
        print("[sim] scenario done; still answering dashboard commands (Ctrl+C to stop)")

    def run(self):
        self.c.connect(self.a.broker, self.a.port, keepalive=60)
        self.c.loop_start()
        def flusher():
            while True:
                self.flush(); time.sleep(0.5)
        threading.Thread(target=flusher, daemon=True).start()
        if self.a.scenario == "demo":
            threading.Thread(target=self.scenario_demo, daemon=True).start()
        try:
            while True:
                time.sleep(10 if self.state == "ALARM" or self.latched else 30)
                self.publish_status()
        except KeyboardInterrupt:
            pass
        finally:
            self.c.loop_stop()
            self.c.disconnect()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--broker", default="localhost")
    p.add_argument("--port", type=int, default=1883)
    p.add_argument("--device", default="tracker-demo")
    p.add_argument("--pin", default="1234")
    p.add_argument("--lat", type=float, default=20.980900, help="Start latitude (demo value)")
    p.add_argument("--lon", type=float, default=105.787300, help="Start longitude (demo value)")
    p.add_argument("--scenario", choices=["idle", "demo"], default="demo")
    p.add_argument("--step", type=float, default=2.0, help="Seconds between scenario steps")
    p.add_argument("--offline", type=float, default=75.0, help="Seconds without 4G in the demo")
    SimDevice(p.parse_args()).run()


if __name__ == "__main__":
    main()
