#!/usr/bin/env python3
"""Fire Chrysler fob functions over CAN via the JveLockCommand param.

The car controller polls the param and replays the keyless hub's own fob
frame (0x1C0) while the car is stopped. Run from the repo root on the
comma three, car parked:

    python3 -m jvePilot.fire_lock lock|unlock|driver_door|passenger_door|rear_gate|remote_start|remote_stop

The door and gate pulses carry no open-vs-close direction; the car decides
based on its current state. Remote start/stop are only honored by the car
when its own preconditions (park, locked, etc.) are met.
"""
import os
import sys

# make `openpilot.cereal` importable whether invoked by path or as -m
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT not in sys.path:
  sys.path.insert(0, _ROOT)

from openpilot.common.params import Params

CMDS = ("lock", "unlock", "driver_door", "passenger_door", "rear_gate", "remote_start", "remote_stop")


def main():
  if len(sys.argv) != 2 or sys.argv[1] not in CMDS:
    print(f"usage: python3 -m jvePilot.fire_lock {'|'.join(CMDS)}")
    raise SystemExit(1)
  cmd = sys.argv[1]
  Params().put("JveLockCommand", cmd)
  print(f"sent {cmd!r}. the car responds within ~0.5 s if its preconditions are met.")


if __name__ == "__main__":
  main()