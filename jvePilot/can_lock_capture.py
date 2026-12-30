#!/usr/bin/env python3
"""
CAN capture for discovering Chrysler Pacifica fob and HVAC frames.

Receive-only. Records the 'can' service to a timestamped log while you
actuate each feature, dropping a MARK line at each step so every
actuation can be isolated and diffed later. Sends nothing to the car.

Run from the repo root on the comma three:

    python3 -m jvePilot.can_lock_capture [--preset fob|hvac] [--out PATH]

Car parked, in Park. Needs an interactive terminal so it can wait for your
Enter between steps. Edit the step lists freely; skip anything your trim
does not have.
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


# Two presses each so every payload can be proven replayable (no rolling
# counter). Skip any button your fob lacks. Engine must be OFF for the
# remote start pair; the prompts give time to set that up.
FOB_STEPS = [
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

# Same idea for the climate panel: actuate each control twice so a
# setpoint byte (which moves) is distinguishable from a pulse command
# (which repeats). Toggles are shown in both states. Skip anything the
# trim does not have. Seat/wheel buttons cycle: press until the indicator
# shows the stated level. AUTO runs last because it overrides the manual
# settings; SYNC follows it with the system back in manual.
HVAC_STEPS = [
  ("A/C POWER on #1", 6),
  ("A/C POWER off #1", 6),
  ("A/C POWER on #2       <- must match first on", 6),
  ("TEMP up #1", 5),
  ("TEMP up #2            <- compare: value moves or repeats?", 5),
  ("TEMP down #1", 5),
  ("TEMP down #2          <- must match first down", 5),
  ("FAN up #1", 5),
  ("FAN up #2             <- compare: level moves or repeats?", 5),
  ("FAN down #1", 5),
  ("FAN down #2           <- must match first down", 5),
  ("MODE change #1", 6),
  ("MODE change #2        <- next position in the cycle", 6),
  ("RECIRC on", 6),
  ("RECIRC off            <- must match first off", 6),
  ("FRONT DEFROST on", 6),
  ("FRONT DEFROST off     <- must match first off", 6),
  ("REAR DEFROST on", 6),
  ("REAR DEFROST off      <- must match first off", 6),
  # Seats and wheel heat usually need ignition RUN/ACC; engine stays off.
  ("-- ignition RUN/ACC if the seat buttons do not light up", 8),
  ("DRIVER SEAT HEATER -> 1", 5),
  ("DRIVER SEAT HEATER -> 2", 5),
  ("DRIVER SEAT HEATER -> OFF", 5),
  ("DRIVER SEAT HEATER -> 1    <- repeat, must match", 5),
  ("DRIVER SEAT HEATER -> 2    <- repeat, must match", 5),
  ("DRIVER SEAT HEATER -> OFF  <- repeat, must match", 5),
  ("PASSENGER SEAT HEATER -> 1", 5),
  ("PASSENGER SEAT HEATER -> 2", 5),
  ("PASSENGER SEAT HEATER -> OFF", 5),
  ("PASSENGER SEAT HEATER -> 1    <- repeat, must match", 5),
  ("PASSENGER SEAT HEATER -> 2    <- repeat, must match", 5),
  ("PASSENGER SEAT HEATER -> OFF  <- repeat, must match", 5),
  ("DRIVER SEAT COOL -> 1", 5),
  ("DRIVER SEAT COOL -> 2", 5),
  ("DRIVER SEAT COOL -> OFF", 5),
  ("DRIVER SEAT COOL -> 1    <- repeat, must match", 5),
  ("DRIVER SEAT COOL -> 2    <- repeat, must match", 5),
  ("DRIVER SEAT COOL -> OFF  <- repeat, must match", 5),
  ("PASSENGER SEAT COOL -> 1", 5),
  ("PASSENGER SEAT COOL -> 2", 5),
  ("PASSENGER SEAT COOL -> OFF", 5),
  ("PASSENGER SEAT COOL -> 1    <- repeat, must match", 5),
  ("PASSENGER SEAT COOL -> 2    <- repeat, must match", 5),
  ("PASSENGER SEAT COOL -> OFF  <- repeat, must match", 5),
  ("STEERING WHEEL HEAT -> press through every level, back to OFF", 10),
  ("STEERING WHEEL HEAT -> same again <- must match", 10),
  ("AUTO on                  <- leave it; let it adjust", 12),
  ("AUTO off                 <- back to manual", 8),
  ("AUTO on #2               <- must match first on", 12),
  ("AUTO off again           <- manual for the SYNC test", 8),
  ("SYNC on", 6),
  ("SYNC off                 <- must match first off", 6),
]


# Tests the Uconnect remote path: if the paid app's climate command reaches
# a bus we tap, it shows up as an isolated burst around each REMOTE mark.
# A physical button press is included as a positive control for the local
# path. Send each remote command from the phone, then press Enter.
REMOTE_STEPS = [
  ("IDLE baseline", 20),
  ("PHYSICAL: press FAN UP once now, then Enter", 12),
  ("PHYSICAL: press FAN DOWN once now, then Enter", 12),
  ("IDLE", 15),
  ("REMOTE: send A/C or climate ON from the app now, then Enter", 50),
  ("IDLE", 15),
  ("REMOTE: send the SAME climate command again, then Enter", 50),
  ("IDLE", 15),
  ("REMOTE: remote START with climate if your app has it, then Enter", 90),
  ("IDLE", 15),
  ("REMOTE: remote STOP now, then Enter", 60),
  ("END", 10),
]


def main():
  ap = argparse.ArgumentParser(description="Capture CAN for fob/HVAC feature discovery (receive-only).")
  ap.add_argument("--preset", choices=("fob", "hvac", "remote"), default="fob", help="which feature set to walk through")
  ap.add_argument("--out", default=None, help="output log path (default: /tmp/can_<preset>_<timestamp>.log)")
  args = ap.parse_args()

  steps = {"fob": FOB_STEPS, "hvac": HVAC_STEPS, "remote": REMOTE_STEPS}[args.preset]
  out = args.out or f"/tmp/can_{args.preset}_{time.strftime('%Y%m%d_%H%M%S')}.log"
  sock = messaging.sub_sock("can", conflate=False, timeout=100)
  stop = threading.Event()
  lock = threading.Lock()
  stats = {"frames": 0}

  print(f"logging to {out}")
  print("car parked, in Park. Follow the prompts; Ctrl-C to abort.\n")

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