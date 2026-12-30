#!/usr/bin/env python3
"""
CAN capture for discovering the Chrysler Pacifica fob frames.

Receive-only. Records the 'can' service to a timestamped log while you
actuate each fob feature, dropping a MARK line at each step so every
actuation can be isolated and diffed later. Sends nothing to the car.

Run from the repo root on the comma three:

    python3 -m jvePilot.can_lock_capture [--out PATH]

Car parked, engine on, in Park for the door steps; the prompts pause long
enough to turn the engine off before remote start. Needs an interactive
terminal so it can wait for your Enter between steps.
"""
import argparse
import os
import sys
import threading
import time
from collections import Counter

# make `openpilot.cereal` importable whether invoked by path or as -m
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT not in sys.path:
  sys.path.insert(0, _ROOT)

from openpilot.cereal import messaging


def _writer(sock, fh, lock, stop, stats):
  while not stop.is_set():
    try:
      events = messaging.drain_sock(sock, wait_for_one=True)
    except Exception:
      break
    now = time.time()
    with lock:
      for ev in events:
        try:
          frames = ev.can
        except Exception:
          continue
        for m in frames:
          # timestamp  bus  addr(hex)  data(hex)
          fh.write(f"{now:.6f}\t{m.src}\t{m.address:x}\t{m.dat.hex()}\n")
          stats["frames"] += 1
      fh.flush()


def _mark(fh, lock, label):
  with lock:
    fh.write(f"{time.time():.6f}\tMARK\t{label}\n")
    fh.flush()
  print(f"  >> {label}")


def _summarize(path):
  total = 0
  buses = Counter()
  addrs = Counter()
  with open(path) as fh:
    for line in fh:
      if "\tMARK\t" in line:
        continue
      parts = line.rstrip("\n").split("\t")
      if len(parts) != 4:
        continue
      total += 1
      buses[parts[1]] += 1
      addrs[parts[2]] += 1
  print(f"\nframes logged: {total}")
  print(f"per-bus: {dict(buses)}")
  print("top addresses (sanity check; the lock frame is low-count, unlikely to rank here):")
  for addr, n in addrs.most_common(15):
    print(f"  0x{addr}  {n}")


def main():
  ap = argparse.ArgumentParser(description="Capture CAN for fob feature discovery (receive-only).")
  ap.add_argument("--out", default=None, help="output log path (default: /tmp/can_lock_<timestamp>.log)")
  args = ap.parse_args()

  out = args.out or f"/tmp/can_lock_{time.strftime('%Y%m%d_%H%M%S')}.log"
  sock = messaging.sub_sock("can", conflate=False, timeout=100)
  stop = threading.Event()
  lock = threading.Lock()
  stats = {"frames": 0}

  print(f"logging to {out}")
  print("car parked, engine on, in Park. You will be prompted to turn the engine off before remote start. Ctrl-C to abort.\n")

  # Two presses each so every payload can be proven replayable (no rolling
  # counter). Skip any button your fob lacks. Engine must be OFF for the
  # remote start pair; the prompts give time to set that up.
  steps = [
    ("LOCK #1", 6),
    ("LOCK #2             <- must match #1", 6),
    ("UNLOCK #1", 6),
    ("UNLOCK #2           <- must match #1", 6),
    ("DRIVER DOOR OPEN #1", 6),
    ("DRIVER DOOR OPEN #2       <- must match #1", 6),
    ("PASSENGER DOOR OPEN #1", 6),
    ("PASSENGER DOOR OPEN #2      <- must match #1", 6),
    ("REAR GATE OPEN #1", 6),
    ("REAR GATE OPEN #2         <- must match #1", 6),
    ("DRIVER DOOR CLOSE #1", 6),
    ("DRIVER DOOR CLOSE #2       <- must match #1", 6),
    ("PASSENGER DOOR CLOSE #1", 6),
    ("PASSENGER DOOR CLOSE #2      <- must match #1", 6),
    ("REAR GATE CLOSE #1", 6),
    ("REAR GATE CLOSE #2         <- must match #1", 6),
    ("-- turn engine OFF, then: REMOTE START #1", 12),
    ("REMOTE STOP #1", 12),
    ("REMOTE START #2            <- must match #1", 12),
    ("REMOTE STOP #2              <- must match #1", 12),
  ]

  try:
    with open(out, "w") as fh:
      th = threading.Thread(target=_writer, args=(sock, fh, lock, stop, stats), daemon=True)
      th.start()

      try:
        time.sleep(2)
        if stats["frames"] == 0:
          print("WARNING: no CAN traffic seen. Is openpilot/pandad running?\n")
        _mark(fh, lock, "BASELINE start (idle)")
        time.sleep(13)

        for instruction, quiet in steps:
          try:
            input(f">>> {instruction}  [Enter]")
          except EOFError:
            pass
          _mark(fh, lock, instruction)
          time.sleep(quiet)

        _mark(fh, lock, "END baseline (idle)")
        time.sleep(8)
      except KeyboardInterrupt:
        print("\ninterrupted; stopping capture")
      finally:
        stop.set()
        th.join(timeout=2)
  finally:
    _summarize(out)
    print(f"\nwrote {out}")


if __name__ == "__main__":
  main()