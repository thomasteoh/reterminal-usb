"""MQTT bridge with Home Assistant discovery.

Publishes (retained) under reterminal/<id>/:
    state         JSON: temperature, humidity, battery, usb_power, ... (every status refresh)
    availability  online / offline (last will)
    button        "<key>_<kind>", e.g. green_short, left_double, green+left_combo
Subscribes to reterminal/<id>/cmd/:
    text          payload: text to show
    url           payload: URL to render and show
    buzz          payload: melody name, "HZ:MS,HZ:MS,..." or nothing for a beep
    led           payload: on, off or blink

Home Assistant gets sensors (temperature, humidity, battery, USB power,
offline) and device triggers for each key's short/long/double press.

    daemon.py --mqtt mqtt://user@broker.local:1883
Password: environment variable RETERMINAL_MQTT_PASSWORD (kept off the command line).
"""
from __future__ import annotations

import json
import logging
import os
import threading
from urllib.parse import urlsplit

import reterminal as rt

log = logging.getLogger("reterminal.mqtt")

SENSORS = [
    # key in state, name, device_class, unit, component
    ("temperature", "Temperature", "temperature", "°C", "sensor"),
    ("humidity", "Humidity", "humidity", "%", "sensor"),
    ("battery", "Battery", "battery", "%", "sensor"),
    ("battery_voltage", "Battery voltage", "voltage", "V", "sensor"),
    ("usb_power", "USB power", "plug", None, "binary_sensor"),
    ("offline", "Offline mode", None, None, "binary_sensor"),
]
TRIGGER_KINDS = {"short": "button_short_press", "long": "button_long_press", "double": "button_double_press"}


def state_from_status(s: dict) -> dict:
    return {
        "temperature": s.get("temp_c"),
        "humidity": s.get("humidity"),
        "battery": s.get("battery_pct"),
        "battery_voltage": round(s["battery_mv"] / 1000, 2) if s.get("battery_mv") else None,
        "usb_power": "ON" if s.get("usb_power") else "OFF",
        "offline": "ON" if s.get("offline") else "OFF",
        "frames_drawn": s.get("frames_drawn"),
        "uptime_s": round(s.get("uptime_ms", 0) / 1000),
    }


def discovery_messages(dev_id: str, base: str, info: dict) -> list[tuple[str, dict]]:
    """(topic, payload) pairs for Home Assistant MQTT discovery."""
    device = {"identifiers": [f"reterminal_{dev_id}"], "name": "reTerminal E1001",
              "manufacturer": "Seeed Studio", "model": "reTerminal E1001",
              "sw_version": info.get("fw", "")}
    out = []
    for key, name, dclass, unit, component in SENSORS:
        cfg = {"name": name, "unique_id": f"reterminal_{dev_id}_{key}", "state_topic": f"{base}/state",
               "value_template": f"{{{{ value_json.{key} }}}}", "availability_topic": f"{base}/availability",
               "device": device}
        if dclass:
            cfg["device_class"] = dclass
        if unit:
            cfg["unit_of_measurement"] = unit
            cfg["state_class"] = "measurement"
        out.append((f"homeassistant/{component}/reterminal_{dev_id}/{key}/config", cfg))
    for i, key in enumerate(rt.KEY_NAMES.values(), 1):
        for kind, ha_type in TRIGGER_KINDS.items():
            out.append((f"homeassistant/device_automation/reterminal_{dev_id}/{key}_{kind}/config", {
                "automation_type": "trigger", "topic": f"{base}/button", "payload": f"{key}_{kind}",
                "type": ha_type, "subtype": f"button_{i}", "device": device}))
    return out


class MqttBridge(threading.Thread):
    def __init__(self, url: str, worker, renderer, client_factory=None):
        super().__init__(daemon=True, name="mqtt")
        u = urlsplit(url if "//" in url else "mqtt://" + url)
        if u.scheme not in ("mqtt", ""):
            raise ValueError("--mqtt takes mqtt://[user@]host[:port] (TLS is not supported)")
        self.host, self.port = u.hostname or "localhost", u.port or 1883
        self.user = u.username
        self.password = os.environ.get("RETERMINAL_MQTT_PASSWORD")
        self.worker, self.renderer = worker, renderer
        self.dev_id = ""
        self.base = ""
        self._factory = client_factory
        self.client = None
        self._announced = None

    def _make_client(self):
        if self._factory:
            return self._factory()
        import paho.mqtt.client as mqtt
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"reterminal-{self.dev_id}")

    def setup(self):
        self.dev_id = self.worker.info.get("mac", "unknown").replace(":", "").lower()
        self.base = f"reterminal/{self.dev_id}"
        c = self.client = self._make_client()
        if self.user:
            c.username_pw_set(self.user, self.password)
        c.will_set(f"{self.base}/availability", "offline", retain=True)
        c.on_connect = self._on_connect
        c.on_message = self._on_message
        c.connect_async(self.host, self.port)
        c.loop_start()

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        log.info("connected to MQTT %s:%d (%s)", self.host, self.port, reason_code)
        client.subscribe(f"{self.base}/cmd/#")
        self._announce()

    def _announce(self):
        c = self.client
        for topic, payload in discovery_messages(self.dev_id, self.base, self.worker.info):
            c.publish(topic, json.dumps(payload), retain=True)
        c.publish(f"{self.base}/availability", "online" if self.worker.connected.is_set() else "offline", retain=True)
        if self.worker.status_cache:
            c.publish(f"{self.base}/state", json.dumps(state_from_status(self.worker.status_cache)), retain=True)

    def handle_command(self, cmd: str, payload: str):
        """Run on the paho thread; draws block it for a few seconds, which is fine."""
        if cmd == "text":
            self.worker.draw(rt.render_text(payload or " ", 64), dither=False)
        elif cmd == "url":
            if not payload.startswith(("http://", "https://")):
                raise ValueError("url must be http or https")
            self.worker.draw(self.renderer.render(url=payload))
        elif cmd == "buzz":
            notes = rt.parse_notes(payload) if payload else [(2700, 100)]
            self.worker.submit(lambda d: d.melody(notes))
        elif cmd == "led":
            on, blink = payload in ("on", "blink"), payload == "blink"
            self.worker.submit(lambda d: d.led(on, 200 if blink else 0, 800 if blink else 0))
        else:
            raise ValueError(f"unknown command {cmd!r}")

    def _on_message(self, client, userdata, msg):
        cmd = msg.topic.rsplit("/", 1)[-1]
        try:
            self.handle_command(cmd, msg.payload.decode("utf-8", "replace").strip())
        except Exception as e:  # noqa: BLE001 - a bad command must not kill the client thread
            log.warning("mqtt command %s failed: %s", cmd, e)

    def on_event(self, ev: dict):
        c, base = self.client, self.base
        t = ev.get("type")
        if t == "button" and ev.get("kind") in ("short", "long", "double", "combo"):
            c.publish(f"{base}/button", f"{ev['key']}_{ev['kind']}")
        elif t == "status":
            c.publish(f"{base}/state", json.dumps(state_from_status(ev["status"])), retain=True)
        elif t == "connected":
            c.publish(f"{base}/availability", "online", retain=True)
        elif t == "disconnected":
            c.publish(f"{base}/availability", "offline", retain=True)

    def run(self):
        q = self.worker.subscribe()
        self.worker.connected.wait()  # need the MAC for topic names
        self.setup()
        while True:
            self.on_event(q.get())
