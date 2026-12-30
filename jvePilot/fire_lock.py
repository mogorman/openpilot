#!/usr/bin/env python3
"""Fire the Chrysler door locks over CAN via the JveLockCommand param.

The car controller polls the param and replays the keyless hub's own fob
frame (0x1C0) while the car is stopped. Run from the repo root on the
comma three, car parked:

    python3 -m jvePilot.fire_lock lock
    python3 -m jvePilot.fire_lock unlock
"""
import os
import sys

# make `openpilot.cereal` importable whether invoked by path or as -m
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT not in sys.path:
  sys.path.insert(0, _ROOT)

from openpilot.common.params import Params


def main():
  if len(sys.argv) != 2 or sys.argv[1] not in ("lock", "unlock"):
    print("usage: python3 -m jvePilot.fire_lock lock|unlock")
    raise SystemExit(1)
  cmd = sys.argv[1]
  Params().put("JveLockCommand", cmd)
  print(f"sent {cmd!r}. doors respond within ~0.5 s if the car is stopped.")


if __name__ == "__main__":
  main()