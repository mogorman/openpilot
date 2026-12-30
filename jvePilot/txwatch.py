#!/usr/bin/env python3
"""Log every frame our own side transmits (src 128) for a few seconds.

Diagnostic companion to fire_lock/fire_hvac: proves whether the injected
frame actually reaches the wire, independent of what the car does with it.
Run on the comma three with the venv python:

    /usr/local/venv/bin/python3 /tmp/txwatch.py [seconds]
"""
import sys
import time

sys.path.insert(0, "/data/openpilot")
from openpilot.cereal import messaging

def main():
  dur = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
  sock = messaging.sub_sock("can", conflate=False, timeout=100)
  t_end = time.time() + dur
  n = 0
  with open("/tmp/txwatch.log", "w") as f:
    while time.time() < t_end:
      for ev in messaging.drain_sock(sock, wait_for_one=True):
        try:
          frames = ev.can
        except Exception:
          continue
        for m in frames:
          if m.src == 128:
            f.write(f"{time.time():.3f} {m.address:x} {m.dat.hex()}\n")
            n += 1
        f.flush()
  print(f"logged {n} TX frames to /tmp/txwatch.log")

if __name__ == "__main__":
  main()