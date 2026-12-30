#!/usr/bin/env python3
"""Expose the Pacifica to Home Assistant over MQTT.

Reads the openpilot `can` service, publishes Home Assistant discovery +
state (doors, liftgate, engine, gear, parking brake, speed), and
subscribes to command topics that write JveLockCommand for the car
controller (lock, unlock, sliding doors, liftgate, remote start/stop).

Settings live in params (Developer > MQTT bridge in the UI):
  JveMqttEnabled         toggle the bridge on/off
  JveMqttHost            broker host or URI (mqtt://host:port)
  JveMqttPort            broker port (default 1883)
  JveMqttUsername        broker username
  JveMqttPassword        broker password
  JveMqttBaseTopic       topic prefix (default jve/pacifica)
  JveMqttDiscoveryPrefix HA discovery prefix (default homeassistant)
  JveMqttDeviceName      device name in HA (default Pacifica)

State updates publish immediately on change, and the full snapshot is
republished every 30 s on road / 60 s off road. Changing a setting
reconnects the bridge without a restart.

Run from the repo root on the comma three (also run by manager as mqttd):
    python3 -m jvePilot.ha_mqtt
"""
import json
import os
import sys
import time

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT not in sys.path:
  sys.path.insert(0, _ROOT)
for _dep in ("/data/jvePilot_deps", os.path.join(_ROOT, ".deps")):
  if os.path.isdir(_dep) and _dep not in sys.path:
    sys.path.insert(0, _dep)

# CAN ids on the Pacifica PT bus (see opendbc chrysler_pacifica_2017_hybrid.dbc)
BCM_1 = 0x334   # doors, liftgate, parking brake switch
ECM_1 = 0x108   # engine rpm
GEAR = 0x2EA    # PRNDL
ESP_8 = 0x11C   # vehicle speed

ENGINE_ON_RPM = 400
GEAR_NAMES = {1: "P", 2: "R", 3: "N", 4: "D", 5: "L"}

# entity id -> (component, name, extra discovery fields)
ENTITIES = {
  "fl_door": ("binary_sensor", "Driver Door", {"device_class": "door"}),
  "fr_door": ("binary_sensor", "Passenger Door", {"device_class": "door"}),
  "rl_door": ("binary_sensor", "Rear Left Door", {"device_class": "door"}),
  "rr_door": ("binary_sensor", "Rear Right Door", {"device_class": "door"}),
  "liftgate": ("binary_sensor", "Liftgate", {"device_class": "opening"}),
  "engine_running": ("binary_sensor", "Engine Running", {"device_class": "running"}),
  "engine_rpm": ("sensor", "Engine RPM", {"unit_of_measurement": "rpm",
                                          "state_class": "measurement",
                                          "icon": "mdi:engine"}),
  "gear": ("sensor", "Gear", {"icon": "mdi:car-shift-pattern"}),
  "speed": ("sensor", "Speed", {"unit_of_measurement": "km/h",
                                "device_class": "speed",
                                "state_class": "measurement"}),
  "parking_brake": ("binary_sensor", "Parking Brake", {"icon": "mdi:parking"}),
}

# command id (JveLockCommand value) -> HA button name
COMMANDS = {
  "lock": "Lock",
  "unlock": "Unlock",
  "remote_start": "Remote Start",
  "remote_stop": "Remote Stop",
  "driver_door": "Driver Sliding Door",
  "passenger_door": "Passenger Sliding Door",
  "rear_gate": "Liftgate",
}

# analog sensors publish at most this often (seconds)
THROTTLE = {"engine_rpm": 1.0, "speed": 0.5}
STALE_S = 15.0
REFRESH_ONROAD_S = 30.0
REFRESH_OFFROAD_S = 60.0


def decode(addr, d):
  """Return {entity_id: value} updates for one CAN frame (bytes `d`)."""
  out = {}
  if addr == BCM_1 and len(d) >= 3:
    b2 = d[2]
    out["fl_door"] = bool(b2 & 0x02)
    out["fr_door"] = bool(b2 & 0x04)
    out["rl_door"] = bool(b2 & 0x08)
    out["rr_door"] = bool(b2 & 0x10)
    out["liftgate"] = bool(b2 & 0x40)
    out["parking_brake"] = bool(b2 & 0x80)
  elif addr == ECM_1 and len(d) >= 2:
    rpm = (d[0] << 8) | d[1]
    out["engine_rpm"] = rpm
    out["engine_running"] = rpm > ENGINE_ON_RPM
  elif addr == GEAR and len(d) >= 1:
    out["gear"] = GEAR_NAMES.get(d[0] & 0x07, "unknown")
  elif addr == ESP_8 and len(d) >= 6:
    out["speed"] = round(((d[4] << 8) | d[5]) * 0.0078125, 1)
  return out


def fmt(v):
  if isinstance(v, bool):
    return "ON" if v else "OFF"
  if isinstance(v, float):
    return f"{v:.1f}"
  return str(v)


def parse_host(raw, port_default):
  """Accept host, host:port, or mqtt://host:port."""
  h = raw.strip()
  if "://" in h:
    h = h.split("://", 1)[1]
  h = h.rstrip("/")
  port = port_default
  if h.count(":") == 1:
    host, p = h.rsplit(":", 1)
    if p.isdigit():
      h, port = host, int(p)
  return h, port


def read_config(params):
  """Current bridge settings from params, or None if params aren't ready."""
  try:
    host_raw = (params.get("JveMqttHost", return_default=True) or "").strip()
    port = int(params.get("JveMqttPort", return_default=True) or 1883)
    host, port = parse_host(host_raw, port)
    return {
      "enabled": params.get_bool("JveMqttEnabled"),
      "host": host,
      "port": port,
      "username": params.get("JveMqttUsername", return_default=True) or "",
      "password": params.get("JveMqttPassword", return_default=True) or "",
      "base": ((params.get("JveMqttBaseTopic", return_default=True) or "").strip() or "jve/pacifica").rstrip("/"),
      "disc": ((params.get("JveMqttDiscoveryPrefix", return_default=True) or "").strip() or "homeassistant").rstrip("/"),
      "name": ((params.get("JveMqttDeviceName", return_default=True) or "").strip() or "Pacifica"),
    }
  except Exception:
    return None


def run_session(mqtt, messaging, params, cfg, sock):
  """One connected MQTT session. Returns when the config changes."""
  host, port = cfg["host"], cfg["port"]
  base, disc = cfg["base"], cfg["disc"]
  avail_topic = f"{base}/availability"
  device = {
    "identifiers": ["jve_pacifica"],
    "name": cfg["name"],
    "manufacturer": "Chrysler",
    "model": "Pacifica Hybrid",
    "sw_version": "jvePilot",
  }
  availability = [{"topic": avail_topic,
                   "payload_available": "online",
                   "payload_not_available": "offline"}]

  try:
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="jve-ha-pacifica")
  except AttributeError:
    client = mqtt.Client(client_id="jve-ha-pacifica")
  if cfg["username"]:
    client.username_pw_set(cfg["username"], cfg["password"])
  client.will_set(avail_topic, "offline", qos=1, retain=True)
  client.reconnect_delay_set(min_delay=1, max_delay=60)

  conn_gen = [0]
  avail_online = [False]

  def discovery_payloads():
    out = {}
    for eid, (comp, name, extra) in ENTITIES.items():
      p = {
        "name": name,
        "unique_id": f"jve_pacifica_{eid}",
        "state_topic": f"{base}/{eid}",
        "availability": availability,
        "device": device,
      }
      p.update(extra)
      out[f"{disc}/{comp}/jve_pacifica_{eid}/config"] = p
    for cid, name in COMMANDS.items():
      uid = f"jve_pacifica_cmd_{cid}"
      out[f"{disc}/button/{uid}/config"] = {
        "name": name,
        "unique_id": uid,
        "command_topic": f"{base}/cmd/{cid}",
        "payload_press": "press",
        "availability": availability,
        "device": device,
      }
    return out

  def on_connect(c, userdata, flags, rc, *args):
    if getattr(rc, "value", rc) != 0:
      print(f"ha_mqtt: connect refused: {rc}", flush=True)
      return
    print(f"ha_mqtt: connected to {host}:{port}", flush=True)
    for topic, payload in discovery_payloads().items():
      c.publish(topic, json.dumps(payload), qos=1, retain=True)
    for cid in COMMANDS:
      c.subscribe(f"{base}/cmd/{cid}", qos=1)
    conn_gen[0] += 1
    avail_online[0] = False

  def on_message(c, userdata, msg):
    cid = msg.topic.rsplit("/", 1)[-1]
    if not msg.topic.startswith(f"{base}/cmd/") or cid not in COMMANDS:
      return
    try:
      params.put("JveLockCommand", cid)
      print(f"ha_mqtt: fired {cid}", flush=True)
    except Exception as e:
      print(f"ha_mqtt: command {cid} failed: {e}", flush=True)

  def on_disconnect(c, userdata, *args):
    print("ha_mqtt: disconnected", flush=True)

  client.on_connect = on_connect
  client.on_message = on_message
  client.on_disconnect = on_disconnect
  client.connect_async(host, port, keepalive=30)
  client.loop_start()

  state = {}
  published = {}
  last_pub = {}
  last_frame_t = 0.0
  seen_gen = 0
  next_check = 0.0
  next_refresh = time.monotonic() + REFRESH_OFFROAD_S
  interval = REFRESH_OFFROAD_S

  try:
    while True:
      events = messaging.drain_sock(sock, wait_for_one=True)
      now = time.time()
      for ev in events:
        try:
          frames = ev.can
        except Exception:
          continue
        for m in frames:
          if m.src != 0:
            continue
          state.update(decode(m.address, bytes(m.dat)))
          last_frame_t = now

      mono = time.monotonic()
      if mono >= next_check:
        next_check = mono + 0.5
        cur = read_config(params)
        if cur != cfg:
          return
        interval = REFRESH_OFFROAD_S if params.get_bool("IsOffroad") else REFRESH_ONROAD_S
      if mono >= next_refresh:
        next_refresh = mono + interval
        published.clear()
        avail_online[0] = False

      fresh = last_frame_t > 0 and (now - last_frame_t) < STALE_S
      if fresh != avail_online[0]:
        client.publish(avail_topic, "online" if fresh else "offline", qos=1, retain=True)
        avail_online[0] = fresh

      if not client.is_connected():
        continue
      if conn_gen[0] != seen_gen:
        seen_gen = conn_gen[0]
        published.clear()
      for eid, val in state.items():
        txt = fmt(val)
        if published.get(eid) == txt:
          continue
        t = THROTTLE.get(eid)
        if t and now - last_pub.get(eid, 0.0) < t:
          continue
        published[eid] = txt
        last_pub[eid] = now
        client.publish(f"{base}/{eid}", txt, qos=0, retain=True)
  finally:
    try:
      client.publish(avail_topic, "offline", qos=1, retain=True).wait_for_publish(timeout=1)
      client.loop_stop()
      client.disconnect()
    except Exception:
      pass


def main():
  import paho.mqtt.client as mqtt
  from openpilot.cereal import messaging
  from openpilot.common.params import Params

  params = Params()
  sock = messaging.sub_sock("can", conflate=False, timeout=200)

  cfg = None
  while cfg is None:
    cfg = read_config(params)
    if cfg is None:
      time.sleep(2)

  while True:
    cfg = read_config(params)
    if cfg is None:
      time.sleep(2)
      continue
    if not cfg["enabled"] or not cfg["host"]:
      time.sleep(5)
      continue
    run_session(mqtt, messaging, params, cfg, sock)


if __name__ == "__main__":
  main()
